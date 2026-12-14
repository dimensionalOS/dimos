# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""Estimate the availability of paired workspace fixes at the DimOS recorder.

Use capture times for pairing and recorder receipt tags for latency. The two
timestamps include processing and transport to that subscriber. They cannot
measure the time until a different subscriber issues a motor command.
"""

import math

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from dimos.evals.environments.g1_kitchen import (
    HZ,
    RELEASE,
    SETTLE,
    CameraTimeline,
    FrameArrival,
    KitchenConfig,
)
from dimos.memory.store.base import Store
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.robot.unitree.g1.workspace import WorkspaceEstimate


class WorkspaceTiming(BaseModel):
    """Fixed-rate approximation of the observed stream, including its slow tail."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    survey_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    pairs: int = Field(ge=20)
    pelvis_only: int = Field(ge=0)
    load_only: int = Field(ge=0)
    rate_hz: float = Field(gt=0)
    median_s: float = Field(ge=0)
    p95_s: float = Field(ge=0)
    longest_gap_s: float = Field(gt=0)
    max_delay_s: float = Field(ge=0)

    @classmethod
    def measure(
        cls, store: Store, *, interval: tuple[float, float] | None = None
    ) -> "WorkspaceTiming":
        """Measure when both observations from the same exposure were available."""
        survey, odom, objects = _arrivals(store, interval=interval)
        stamps = sorted(odom.keys() & objects.keys())
        ready = np.array([max(odom[t], objects[t]) for t in stamps])
        delays = ready - stamps
        return cls(
            survey_sha256=survey,
            pairs=len(stamps),
            pelvis_only=len(odom) - len(stamps),
            load_only=len(objects) - len(stamps),
            rate_hz=(len(stamps) - 1) / (stamps[-1] - stamps[0]),
            median_s=float(np.median(delays)),
            p95_s=float(np.percentile(delays, 95)),
            longest_gap_s=float(np.diff(np.sort(ready)).max()),
            max_delay_s=float(delays.max()),
        )

    def apply(self, profile: KitchenConfig, *, slow: bool = False) -> KitchenConfig:
        """Use the nearest control tick for a typical run. Round p95 up for stress."""
        if (
            profile.scenario != "delivery"
            or profile.layout is None
            or profile.layout.survey_sha256 != self.survey_sha256
            or profile.calibration is None
        ):
            raise ValueError("Timing requires a calibrated delivery from this survey")
        ticks = math.ceil(self.p95_s * HZ) if slow else round(self.median_s * HZ)
        return KitchenConfig.model_validate(
            {
                **profile.model_dump(),
                "camera_hz": round(self.rate_hz),
                "camera_timeline": None,
                "camera_delay_ticks": ticks,
            }
        )


def _arrivals(
    store: Store, *, interval: tuple[float, float] | None = None
) -> tuple[str, dict[float, float], dict[float, float]]:
    """Read both receipts before joining. A missing topic is significant."""
    streams: dict[str, type[Odometry | WorkspaceEstimate]] = {
        "odom": Odometry,
        "workspace_estimate": WorkspaceEstimate,
    }
    if missing := set(streams).difference(store.list_streams()):
        raise ValueError(f"Missing workspace observations: {sorted(missing)}")
    survey = frame = None
    arrivals: list[dict[float, float]] = []
    for name, message in streams.items():
        source = store.streams[name]
        previous = -math.inf
        received: dict[float, float] = {}
        rows = source if interval is None else source.time_range(*interval)
        for row in rows:
            sample = row.data
            at = row.tags.get("reception_ts")
            if (
                not isinstance(sample, message)
                or not math.isfinite(row.ts)
                or row.ts <= previous
                or not math.isfinite(sample.ts)
                or abs(sample.ts - row.ts) > 1e-6
                or isinstance(at, bool)
                or not isinstance(at, (int, float))
                or not math.isfinite(at)
                or at < row.ts
            ):
                raise ValueError(f"Invalid capture or reception clock on {name}")
            if not sample.frame_id or (frame is not None and frame != sample.frame_id):
                raise ValueError("The observations must share one workspace frame")
            frame = sample.frame_id
            if isinstance(sample, WorkspaceEstimate):
                if survey is not None and survey != sample.layout.survey_sha256:
                    raise ValueError("The workspace survey changed within the recording")
                survey = sample.layout.survey_sha256
            received[row.ts] = at
            previous = row.ts
        arrivals.append(received)

    odom, objects = arrivals
    stamps = sorted(odom.keys() & objects.keys())
    if len(stamps) < 20 or survey is None:
        raise ValueError("Need at least 20 matching pelvis and load captures to estimate p95")
    return survey, odom, objects


def recorded_delivery(store: Store, profile: KitchenConfig) -> KitchenConfig:
    """Replay the timing only. Each new virtual exposure still needs an optical fix."""
    survey, odom, objects = _arrivals(store)
    if profile.layout is None or survey != profile.layout.survey_sha256:
        raise ValueError("Recording and delivery need the same survey")
    origin = min(odom.keys() & objects.keys())
    ticks = SETTLE + profile.ticks + RELEASE
    frames: list[FrameArrival | None] = [None] * ticks
    stamps = sorted(odom.keys() | objects.keys())
    if stamps[-1] - origin < (ticks - 1) / HZ:
        raise ValueError(f"Record at least {ticks / HZ:g} seconds after the first paired fix")

    # A Unix timestamp stored as a double can land on either side of a
    # half-tick. Bin at microsecond precision, with ties going forward.
    period_us = 1_000_000 // HZ

    def delay(received: float | None, tick: int) -> int | None:
        if received is None:
            return None
        # The first paired capture primes the policy. Thereafter use the
        # nearest exposure tick and never release an update before receipt.
        arrived = round((received - origin) * 1_000_000)
        return (arrived + period_us - 1) // period_us - tick if tick else 0

    for stamp in stamps:
        if stamp < origin:
            continue
        tick = (round((stamp - origin) * 1_000_000) + period_us // 2) // period_us
        if tick >= ticks:
            break
        if frames[tick] is not None:
            raise ValueError(
                "Multiple exposures in one 50 Hz capture slot. Use a slower camera recording"
            )

        frames[tick] = FrameArrival(delay(odom.get(stamp), tick), delay(objects.get(stamp), tick))
    return KitchenConfig.model_validate(
        {
            **profile.model_dump(),
            "camera_hz": HZ,
            "camera_delay_ticks": 0,
            "camera_timeline": CameraTimeline(survey_sha256=survey, frames=tuple(frames)),
        }
    )
