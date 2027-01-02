# Copyright 2026-2027 Dimensional Inc.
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

"""RoboSense Airy rotating scan pattern and range response."""

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.airy.lidar import RETURNS
from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class AiryScan:
    """The Airy's beams over a span of a sweep: every beam at every ``keep_every``-th azimuth step, the kept steps shifted by one each sweep, so any keep_every covers every azimuth within keep_every sweeps."""

    keep_every: int
    # A whole turn's beams: what a GPU lidar holds of the pattern (its rows: step * beams + beam).
    beams: int = airy.BEAMS

    def steps(self, start_ns: int, duration_ns: int) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        """The kept azimuth steps (global indices) over a span, and each one's offset from its start (ns)."""
        if self.keep_every < 1 or start_ns < 0 or duration_ns <= 0:
            raise ValueError("positive keep_every and duration and a nonnegative start required")
        # Both ends of a half-open interval use the first firing at or after
        # the boundary. Use integer arithmetic even far into a simulation.
        rate = round(airy.AZIMUTH_STEPS * airy.FRAME_RATE)
        first = -(-start_ns * rate // 1_000_000_000)
        stop = -(-(start_ns + duration_ns) * rate // 1_000_000_000)
        steps = np.arange(first, stop, dtype=np.int64)
        sweep, step = np.divmod(steps, airy.AZIMUTH_STEPS)
        steps = steps[(step + sweep) % self.keep_every == 0]
        # Multiply only the local step difference to avoid overflowing int64.
        phase = first * 1_000_000_000 - start_ns * rate
        return steps, ((steps - first) * 1_000_000_000 + phase) // rate

    def turn(self) -> NDArray[np.float64]:
        """Every direction of one turn, step-major: the rows ``steps`` index (step mod a turn's steps)."""
        return _directions(np.arange(airy.AZIMUTH_STEPS * airy.BEAMS))

    def rays(
        self, start_ns: int, duration_ns: int
    ) -> tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.uint8]]:
        steps, step_offsets = self.steps(start_ns, duration_ns)
        k = (steps[:, None] * airy.BEAMS + np.arange(airy.BEAMS)).ravel()
        directions = _directions(k)
        offsets = np.repeat(step_offsets, airy.BEAMS)
        return directions, offsets, (k % airy.BEAMS).astype(np.uint8)


def _directions(k: NDArray[np.int64]) -> NDArray[np.float64]:
    """The unit directions of global point indices ``k`` (AiryPattern.directions, for any indices)."""
    azimuth = (
        2.0 * np.pi * (k // airy.BEAMS) / airy.AZIMUTH_STEPS + airy._AZIMUTH_OFFSET[k % airy.BEAMS]
    )
    elevation = airy._ELEVATION[k % airy.BEAMS]
    return np.column_stack(
        [
            np.cos(elevation) * np.cos(azimuth),
            -np.cos(elevation) * np.sin(azimuth),
            np.sin(elevation),
        ]
    )


@dataclass(frozen=True)
class AiryReturns:
    """The Airy's returns (``dimos.simulation.sensors.airy``'s ReturnModel): blind range, a detection range by target reflectivity, grazing dropout, range noise."""

    model: ReturnModel = field(default_factory=lambda: RETURNS)

    def measure(
        self,
        ranges: NDArray[np.float64],
        cos_incidence: NDArray[np.float64],
        rng: np.random.Generator,
        reflectivity: float | NDArray[np.float64] | None = None,
    ) -> NDArray[np.float64]:
        """Measured ranges (negative: no return) of hits on targets of ``reflectivity`` (the model's default_reflectivity when None)."""
        model = self.model
        cosine = np.clip(np.abs(cos_incidence), 0.0, 1.0)
        reach = model.detection_range(
            model.default_reflectivity if reflectivity is None else reflectivity
        )
        keep = np.isfinite(ranges) & (ranges > model.blind_range) & (ranges <= reach)
        incidence = np.degrees(np.arccos(cosine))
        keep &= rng.random(len(ranges)) < np.interp(
            incidence, model.incidence_deg, model.incidence_p_return
        )
        noise = (
            np.hypot(model.noise_floor_m, model.noise_per_m * ranges)
            / np.maximum(cosine, model.min_cos_incidence) ** model.incidence_exponent
        )
        return np.where(keep, ranges + rng.normal(0.0, 1.0, len(ranges)) * noise, -1.0)
