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

"""MuJoCo launch, readiness and settling for live manipulation evals."""

from __future__ import annotations

from collections import deque
import json
import math
import os
from pathlib import Path
import time
from typing import TYPE_CHECKING

from pydantic import Field

from dimos.evals.environments.lib.recorded_poses import last_body_transform
from dimos.evals.environments.sim import Sim, SimConfig

if TYPE_CHECKING:
    from dimos.e2e_tests.dimos_cli_call import DimosCliCall
    from dimos.memory.store.base import Store
    from dimos.memory.stream import Stream
    from dimos.memory.type.observation import Observation
    from dimos.msgs.sensor_msgs.JointState import JointState


class MujocoEnvironmentConfig(SimConfig):
    tracked_bodies: tuple[str, ...] = ()
    settle_on_joints: bool = True
    module_env: dict[str, str] = Field(default_factory=dict)
    ready_streams: tuple[str, ...] = ("color_image", "coordinator_joint_state")
    recorded_topics: tuple[str, ...] = (
        "color_image",
        "camera_info",
        "coordinator_joint_state",
        "tf",
        "body_poses",
        "odom",
    )
    # Full xArm MJCF for the MujocoSimModule; the arm's MujocoArmConnection attaches to it.
    scene: Path | None = None
    base_height: float | None = Field(default=None, ge=0, allow_inf_nan=False)


class MujocoEnvironment(Sim):
    """Run agent evaluations in a MuJoCo scene, with ground-truth object poses recorded on body_poses."""

    config: MujocoEnvironmentConfig

    def configure_launch(self, proc: DimosCliCall) -> None:
        proc.simulator = "mujoco"
        proc.global_args = ["--record-topics", ",".join(self.config.recorded_topics)]
        if self.config.scene is not None:
            proc.extra_env["MUJOCOSIMMODULE__ADDRESS"] = str(self.config.scene.resolve())
        proc.extra_env.update(self.config.module_env)
        if self.config.base_height is not None:
            proc.extra_env["MANIPULATIONMODULE__MODEL__BASE_POSE"] = json.dumps(
                {"frame_id": "world", "position": [0.0, 0.0, self.config.base_height]}
            )
        proc.extra_env.setdefault(
            "MUJOCOSIMMODULE__HEADLESS", os.environ.get("MUJOCOSIMMODULE__HEADLESS", "true")
        )
        if self.config.tracked_bodies:
            proc.extra_env["MUJOCOSIMMODULE__TRACKED_BODIES"] = json.dumps(
                list(self.config.tracked_bodies)
            )

    def prepare_recording(self, recording: Store, path: Path, deadline: float) -> dict[str, Path]:
        self.wait_ready(recording, deadline=deadline)
        return {}

    def wait_ready(self, recording: Store, *, deadline: float) -> None:
        """Wait for fresh samples on every ready stream and a pose for every tracked body."""
        while time.monotonic() < deadline:
            try:
                ages = [
                    time.time() - getattr(recording.streams, name).last().data.ts
                    for name in self.config.ready_streams
                    if name in recording.streams
                ]
                for body in self.config.tracked_bodies:
                    last_body_transform(recording, body)
            except (LookupError, AttributeError):
                ages = []
            if len(ages) == len(self.config.ready_streams) and all(age < 10.0 for age in ages):
                return
            time.sleep(0.1)
        raise TimeoutError(
            f"MuJoCo did not publish fresh {', '.join(self.config.ready_streams)}"
            + (
                f" and poses for {', '.join(self.config.tracked_bodies)}"
                if self.config.tracked_bodies
                else ""
            )
        )

    def _settle_joints(self, recording: Store, budget_s: float) -> None:
        """Wait for quiet joints in both elapsed and recorded time."""
        deadline = time.monotonic() + budget_s
        dwell = self.config.at_rest_s
        joints = recording.streams.coordinator_joint_state
        first_ts = math.inf  # samples from before the first poll do not count
        polls: deque[tuple[float, float]] = deque()  # (poll time, newest stamp) while quiet
        previous: Observation[JointState] | None = None
        while time.monotonic() < deadline:
            try:
                latest = joints.last()
                if time.monotonic() >= deadline:
                    return
                state = latest.data
            except LookupError:
                return
            now = time.monotonic()
            if now >= deadline:
                return
            first_ts = min(first_ts, latest.ts)
            if not self._joints_quiet(state) or not math.isfinite(latest.ts):
                polls.clear()
            elif not polls:
                polls.append((now, latest.ts))
            elif dwell <= 0:
                return
            elif previous is not None and latest.ts > previous.ts and state.ts > previous.data.ts:
                polls.append((now, latest.ts))
                # Joints must have been quiet since the newest poll at least one dwell old.
                # Motion that arrives late then rules out only the polls before it.
                while now - polls[1][0] >= dwell:
                    polls.popleft()
                since, start = polls[0]
                if (
                    now - since >= dwell
                    and first_ts <= latest.ts - dwell
                    and self._joint_window_at_rest(joints, start, previous.ts, latest, deadline)
                ):
                    return
            previous = latest
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            time.sleep(min(self.config.settle_poll_s, remaining))

    def _joints_quiet(self, state: JointState) -> bool:
        limit = self.config.at_rest_rad_s
        if self.config.at_rest_s <= 0:
            # Zero dwell retains the original speed-only poll.
            return not any(abs(speed) > limit for speed in state.velocity)
        return (
            bool(state.velocity)
            and len(state.velocity) == len(state.name)
            and math.isfinite(state.ts)
            and all(math.isfinite(speed) and abs(speed) <= limit for speed in state.velocity)
        )

    def _joint_window_at_rest(
        self,
        joints: Stream[JointState],
        start: float,
        previous_ts: float,
        latest: Observation[JointState],
        deadline: float,
    ) -> bool:
        if time.monotonic() >= deadline:
            return False
        dwell = self.config.at_rest_s
        cutoff = latest.ts - dwell
        names = set(latest.data.name)
        last_ts = latest.ts
        samples = iter(joints.time_range(cutoff, last_ts).order_by("ts", desc=True))
        try:
            # Both advancing an eager reader and loading a lazy payload can decode a row.
            while time.monotonic() < deadline:
                sample = next(samples, None)
                if time.monotonic() >= deadline:
                    return False
                if sample is None:
                    if last_ts <= min(start, cutoff):
                        return True
                    # Quiet so far. Go back at most one dwell at a time, because an eager
                    # reader would also decode the irrelevant rows beyond a full gap.
                    earlier = joints.after(last_ts - dwell)
                    if time.monotonic() >= deadline:
                        return False
                    earlier = earlier.before(min(last_ts, cutoff))
                    if time.monotonic() >= deadline:
                        return False
                    if not earlier.count() or time.monotonic() >= deadline:
                        return False
                    nearest = earlier.last().ts
                    if time.monotonic() >= deadline:
                        return False
                    earlier = earlier.time_range(min(start, nearest), nearest)
                    if time.monotonic() >= deadline:
                        return False
                    earlier = earlier.order_by("ts", desc=True)
                    if time.monotonic() >= deadline:
                        return False
                    samples = iter(earlier)
                    continue
                if last_ts - sample.ts >= dwell:
                    return False
                # If no row lands at the cutoff, the nearest earlier timestamp
                # sustains the interval. Check every row at that timestamp too.
                if sample.ts < cutoff < last_ts:
                    cutoff = sample.ts
                last_ts = sample.ts
                # If the whole window arrived since the last poll, ignore motion before it.
                if previous_ts < sample.ts < cutoff:
                    continue
                if not self._joints_quiet(sample.data) or set(sample.data.name) != names:
                    return False
            return False
        finally:
            close = getattr(samples, "close", None)
            if callable(close):
                close()
            del samples, close
