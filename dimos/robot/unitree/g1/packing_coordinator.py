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

"""Provision one surveyed episode on the existing G1 policy and actuator owner."""

from dataclasses import replace
from pathlib import Path
import time
from typing import Any

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.autoresearch.artifact import digest
from dimos.control.connection_source import PortMessage
from dimos.control.coordinator import TaskConfig
from dimos.control.task import ControlTask
from dimos.control.tasks.g1_sonic_wbc_task.packing import SonicPackingTask
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.perception.localize.pump_bottles import PumpInventory
from dimos.robot.unitree.g1.onboard_workspace import simulated_head_mount
from dimos.robot.unitree.g1.packing import (
    PackingFeedback,
    PackingProgram,
    PackingRecovery,
    PackingSite,
)
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_artifact import open_packing_candidate
from dimos.robot.unitree.g1.packing_sensors import HEAD_RGBD, PackingView
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy
from dimos.robot.unitree.g1.whole_body_coordinator import (
    G1Dex1MotorCoordinator,
    G1Dex1MotorCoordinatorConfig,
)
from dimos.sim2.clock import SensorClock


def _capture_time(stamp: float, clock: SensorClock | None = None) -> float:
    """Map a host acquisition into the control clock, including delivery delay.

    Use the source's time base for age. Only wall-stamped sources follow
    calendar corrections. A late observation must stay late in either case.
    """
    now = time.perf_counter()
    age = (clock.now() if clock else time.time()) - stamp
    if age < 0:
        raise ValueError("Packing measurement has a future acquisition time")
    return now - age


def _view_phase(actions: PackingActions) -> str | None:
    """Match the candidate's request for a view at each stopped target."""
    run = actions.execution
    if run is None or actions.repositioned:
        return "start"
    program = run.program
    if isinstance(program, PackingRecovery):
        if (run.running and program.needs_camera) or (
            run.state == "completed" and program.verified
        ):
            return "start"
        return None
    if not isinstance(program, PackingProgram):
        return None
    if run.running:
        if not program.needs_camera:
            return None
        return "start" if program.phase == "align" else program.phase
    # The source inventory must also stay current between two separate actions.
    if run.state == "completed" and program.loading and program.verified:
        return "retract"
    return None


class G1PackingCoordinatorConfig(G1Dex1MotorCoordinatorConfig):
    packing_bundle: Path
    packing_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    site_file: Path
    pickup_onnx: Path | None = None


class G1PackingCoordinator(G1Dex1MotorCoordinator):
    """The two hands, tracker and action provider remain in the same control tick."""

    config: G1PackingCoordinatorConfig
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    depth_image: In[Image]
    packing_view: In[PackingView]
    packing_capture: Out[String]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        try:
            self._site = PackingSite.model_validate_json(self.config.site_file.read_bytes())
        except BaseException:
            super().stop()
            raise
        self._feedback = PackingFeedback(self._site)
        self._policy: SonicPackingTask | None = None
        self._motors: dict[str, JointState] = {}
        self._paired = self._body_ticks = 0
        self._captured: float | None = None
        self._max_age = 0.0
        self._min_age = float("inf")
        self._last_skew = 0.0
        self._last_positions: tuple[float, float] | None = None
        self._last_efforts: tuple[float, float] | None = None
        self._latest_count: tuple[int, int, float] | None = None
        self._views = 0
        self._pickup_sha256: str | None = None
        self._pickup_frames = 0
        self._rejection: str | None = None
        # This initial wall-clock offset is for diagnostics only.
        self._origin = time.time() - time.perf_counter()

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        path, selected = self.config.packing_bundle, self.config.packing_sha256
        if digest(path) != selected:
            raise ValueError("Packing archive differs from the selected SHA-256")
        with open_packing_candidate(path) as (program, _):
            task = super()._create_task_from_config(cfg)
            if not isinstance(task, SonicPackingTask):
                raise TypeError("Packing requires SONIC with both Dex1 hands")
            task.bind_packing(PackingActions(program, selected, self._feedback))
            if self.config.pickup_onnx is not None:
                self._bind_pickup(task, self.config.pickup_onnx)
            self._policy = task
        return task

    def _bind_pickup(self, task: SonicPackingTask, path: Path) -> None:
        """Share the simulated head camera with the existing packing worker."""
        lens = HEAD_RGBD
        mount = simulated_head_mount(lens.frame_id)
        actor = PickupPolicy(
            path,
            mount.origin_m,
            mount.rotation_xyzw,
            (lens.fx, lens.fy, lens.cx, lens.cy),
        )
        task.pickup_policy = actor
        self._pickup_sha256 = digest(path)

        def observe(image: Image) -> None:
            # SimCameraModule publishes float32 metres. Keep the acquisition
            # time in the same control clock as the measured hand and body.
            actor.depth(image.data, _capture_time(image.ts, self._sensor_clock))
            self._pickup_frames += 1

        self.register_disposable(Disposable(self.depth_image.subscribe(observe)))

    def _command_published(self, robot: str, out: PortMessage) -> None:
        super()._command_published(robot, out)
        # One request per six body commands, as in the 50 Hz stepped run.
        # The display and recording subscriber never schedule perception.
        if robot != "g1" or self._policy is None:
            return
        self._body_ticks += 1
        if self._body_ticks % 6:
            return
        with self._policy.lock:
            actions = self._policy.packing
            phase = _view_phase(actions) if actions else None
        if phase:
            self.packing_capture.publish(String(phase))

    def _motor(self, side: str, message: JointState) -> None:
        if self._policy is None:
            return
        self._motors[side] = message
        left, right = self._motors.get("left"), self._motors.get("right")
        if left is None or right is None or abs(left.ts - right.ts) > 0.005:
            return
        self._motors.clear()
        try:
            with self._policy.lock:
                stamp = min(left.ts, right.ts)
                captured = _capture_time(stamp, self._sensor_clock)
                self._feedback.hands(captured, left, right)
                age = time.perf_counter() - captured
                self._captured = captured
                self._min_age = min(age, self._min_age)
                self._max_age = max(age, self._max_age)
                self._last_skew = left.ts - right.ts
                self._last_positions = left.position[0], right.position[0]
                self._last_efforts = left.effort[0], right.effort[0]
            self._paired += 1
        except ValueError as exc:
            self._rejection = str(exc)

    async def handle_left_motor_state(self, msg: JointState) -> None:
        self._motor("left", msg)

    async def handle_right_motor_state(self, msg: JointState) -> None:
        self._motor("right", msg)

    async def handle_packing_view(self, msg: PackingView) -> None:
        if self._policy is None:
            return
        try:
            prior = self._site
            measured = msg.site
            if (
                abs(measured.source.height - prior.source.height) > 0.02
                or abs(measured.destination.height - prior.destination.height) > 0.02
                or measured.model_copy(
                    update={
                        "source": replace(measured.source, height=prior.source.height),
                        "destination": replace(
                            measured.destination, height=prior.destination.height
                        ),
                    }
                )
                != prior
                or (self._views and measured != self._feedback.site)
            ):
                raise ValueError("Packing view refers to a different station or worktop fit")
            with self._policy.lock:
                view = msg.observation
                if isinstance(view, PumpInventory):
                    self._feedback.count(_capture_time(view.container.ts, self._sensor_clock), view)
                    self._latest_count = (len(view.packed), len(view.loose), view.surface_z)
                else:
                    self._feedback.gap(_capture_time(view.ts, self._sensor_clock), view)
                self._feedback.site = measured
                self._views += 1
        except ValueError as exc:
            self._rejection = str(exc)

    @rpc
    def home_arms(self) -> dict[str, Any]:
        """Stop the current motion and return the arms at the present stance."""
        with self._intent_lock:
            if (
                self._policy is None
                or self._policy is not self._whole_body_task
                or self._tasks_estopped
            ):
                return {
                    "state": "blocked",
                    "reason": "Control unavailable. Check the policy and E-stop",
                }
            try:
                return self._policy.home_arms()
            except ValueError as exc:
                return {"state": "blocked", "reason": str(exc)}

    @rpc
    def get_arm_home_status(self) -> dict[str, Any]:
        """Report progress of the last arm return without issuing a command."""
        with self._intent_lock:
            if self._policy is None:
                return {"state": "idle"}
            return self._policy.arm_home_status()

    @rpc
    def cancel_arm_home(self, execution_id: str | None = None) -> dict[str, Any]:
        """Stop only a return that still owns the arm motion."""
        with self._intent_lock:
            if self._policy is None:
                return {"state": "idle"}
            return self._policy.cancel_arm_home(execution_id)

    @rpc
    def packing_status(self) -> dict[str, Any]:
        """Report which program was provisioned and which measurements have arrived."""
        now = time.perf_counter()
        policy = self._policy
        captured = self._captured
        return {
            "program_bound": bool(
                policy and policy.packing and policy.packing.feedback is self._feedback
            ),
            "shaft_age_s": now - captured if captured is not None else None,
            "clock_drift_s": time.time() - now - self._origin,
            "sensor_clock_offset_ns": self._sensor_clock.offset_ns if self._sensor_clock else None,
            "age_range_s": (self._min_age, self._max_age) if captured is not None else None,
            "shaft_skew_s": self._last_skew,
            "shaft_position_rad": self._last_positions,
            "shaft_effort_nm": self._last_efforts,
            "pumps_packed_loose_height": self._latest_count,
            "candidate_sha256": self.config.packing_sha256,
            "pickup_sha256": self._pickup_sha256,
            "pickup_depth_frames": self._pickup_frames,
            "paired_shafts": self._paired,
            "views": self._views,
            "last_rejection": self._rejection,
        }
