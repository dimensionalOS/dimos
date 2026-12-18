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

"""Measured action provider for a surveyed workstation. No motor or policy ownership."""

from collections import deque
from collections.abc import AsyncIterator
from dataclasses import replace
import os
from pathlib import Path
import time
from typing import Any, ClassVar, Protocol

from pydantic import Field

from dimos.autoresearch.artifact import digest
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String
from dimos.perception.localize.pump_bottles import PumpInventory
from dimos.robot.unitree.g1.body_reference import BodyState, BodyTarget
from dimos.robot.unitree.g1.packing import (
    HAND_MAX_AGE_S,
    HAND_SKEW_S,
    PackingFeedback,
    PackingProgram,
    PackingRecovery,
    PackingSite,
)
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_artifact import open_packing_candidate
from dimos.robot.unitree.g1.packing_control import PackingReference, PickupGuidance
from dimos.robot.unitree.g1.packing_sensors import PackingView
from dimos.robot.unitree.g1.pickup_policy import PickupRequest, PickupResponse
from dimos.sim2.clock import SensorClock, SimulationConfigSpec
from dimos.spec.actions import Action, ActionContext, ActionResult
from dimos.spec.utils import Spec
from dimos.utils.generic import high_rate_worker_gc


class PickupSpec(Spec, Protocol):
    def pickup_enabled(self) -> bool: ...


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
        return "start" if program.phase in ("align", "return") else program.phase
    # The source inventory must also stay current between two separate actions.
    if run.state == "completed" and program.loading and program.verified:
        return "retract"
    return None


class G1PackingSkillsConfig(ModuleConfig):
    packing_bundle: Path
    packing_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    site_file: Path
    bottle_only: bool = False


class G1PackingSkills(Module):
    """Provide contextual actions from registered observations and measured hand feedback."""

    dedicated_worker: ClassVar[bool] = True
    config: G1PackingSkillsConfig
    _simulation: SimulationConfigSpec | None = None
    _pickup: PickupSpec
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    packing_view: In[PackingView]
    packing_capture: Out[String]
    body_state: In[BodyState]
    body_target: Out[BodyTarget]
    pickup_request: Out[PickupRequest]
    pickup_response: In[PickupResponse]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        path, selected = self.config.packing_bundle, self.config.packing_sha256
        try:
            self._site = PackingSite.model_validate_json(self.config.site_file.read_bytes())
            self._feedback = PackingFeedback(self._site, bottle_only=self.config.bottle_only)
            if digest(path) != selected:
                raise ValueError("Packing archive differs from the selected SHA-256")
            with open_packing_candidate(path) as (program, _):
                self._actions = PackingActions(program, selected, self._feedback)
                self._reference = PackingReference(self._actions)
        except BaseException:
            super().stop()
            raise
        self._sensor_clock: SensorClock | None = None
        self._targets = 0
        self._decisions = 0
        self._motors: dict[str, deque[JointState]] = {"left": deque(), "right": deque()}
        self._paired = self._body_ticks = 0
        self._captured: float | None = None
        self._max_age = 0.0
        self._min_age = float("inf")
        self._shaft_samples = [0, 0]
        self._latest_count: tuple[int, int, float] | None = None
        self._views = 0
        self._rejection: str | None = None
        # This initial wall-clock offset is for diagnostics only.
        self._origin = time.time() - time.perf_counter()

    @rpc
    def build(self) -> None:
        super().build()
        if self._simulation is not None:
            self._sensor_clock = SensorClock.from_world(self._simulation)
        if self._pickup.pickup_enabled():
            self._reference.guidance = PickupGuidance(self.pickup_request.publish)

    async def main(self) -> AsyncIterator[None]:
        with high_rate_worker_gc():
            yield

    async def handle_body_state(self, msg: BodyState) -> None:
        with self._reference.lock:
            self._reference.observe(msg)
            target = self._reference.step(time.perf_counter())
            self._body_ticks += 1
            phase = _view_phase(self._actions) if self._body_ticks % 6 == 0 else None
        if target is not None:
            self.body_target.publish(target)
            self._targets += 1
        if phase:
            self.packing_capture.publish(String(phase))

    async def handle_pickup_response(self, msg: PickupResponse) -> None:
        with self._reference.lock:
            guidance = self._reference.guidance
            if guidance:
                before = guidance.decisions
                guidance.receive(msg)
                if guidance.decisions != before:
                    self._decisions += 1

    @rpc
    def action_context(self) -> ActionContext:
        return self._reference.action_context()

    @rpc
    def start_action(self, action: Action, revision: str) -> ActionResult:
        return self._reference.start_action(Action.model_validate(action), revision)

    @rpc
    def cancel_action(self, action_id: str) -> ActionResult:
        return self._reference.cancel_action(action_id)

    def _motor(self, side: str, message: JointState) -> None:
        if self.config.bottle_only:
            hand = 0 if side == "left" else 1
            try:
                with self._reference.lock:
                    captured = _capture_time(message.ts, self._sensor_clock)
                    self._feedback.hand(hand, captured, message)
                    self._shaft_samples[hand] += 1
                    self._record_age(captured)
            except ValueError as exc:
                self._rejection = str(exc)
            return
        # Wrist subscriptions are individually ordered but can interleave as
        # L0, L1, R0, R1. A single slot per hand would lose the first pair.
        queue = self._motors[side]
        queue.append(message)
        while message.ts - queue[0].ts > HAND_MAX_AGE_S:
            queue.popleft()
        lefts, rights = self._motors["left"], self._motors["right"]
        while lefts and rights:
            skew = lefts[0].ts - rights[0].ts
            if abs(skew) <= HAND_SKEW_S:
                self._pair(lefts.popleft(), rights.popleft())
            elif skew > 0:
                rights.popleft()
            else:
                lefts.popleft()

    def _pair(self, left: JointState, right: JointState) -> None:
        try:
            with self._reference.lock:
                stamp = min(left.ts, right.ts)
                captured = _capture_time(stamp, self._sensor_clock)
                self._feedback.hands(captured, left, right)
                self._paired += 1
                self._record_age(captured)
        except ValueError as exc:
            self._rejection = str(exc)

    def _record_age(self, captured: float) -> None:
        age = time.perf_counter() - captured
        self._captured = captured
        self._min_age = min(age, self._min_age)
        self._max_age = max(age, self._max_age)

    async def handle_left_motor_state(self, msg: JointState) -> None:
        self._motor("left", msg)

    async def handle_right_motor_state(self, msg: JointState) -> None:
        self._motor("right", msg)

    async def handle_packing_view(self, msg: PackingView) -> None:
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
            with self._reference.lock:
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
        with self._reference.lock:
            if reason := self._reference._blocking_reason():
                return {"state": "blocked", "reason": reason}
            try:
                return self._reference.home_arms()
            except ValueError as exc:
                return {"state": "blocked", "reason": str(exc)}

    @rpc
    def get_arm_home_status(self) -> dict[str, Any]:
        return self._reference.arm_home_status()

    @rpc
    def cancel_arm_home(self, execution_id: str | None = None) -> dict[str, Any]:
        return self._reference.cancel_arm_home(execution_id)

    @rpc
    def packing_status(self) -> dict[str, Any]:
        """Report observation, action and decision counts without querying any controller."""
        with self._reference.lock:
            now = time.perf_counter()
            captured = self._captured
            run = self._reference.execution
            left, right = self._feedback.shafts
            samples = (
                tuple(self._shaft_samples)
                if self.config.bottle_only
                else (self._paired, self._paired)
            )
            if self.config.bottle_only and run and isinstance(run.program, PackingProgram):
                selected = (left, right)[run.program.hand]
                captured = selected.captured if selected else None
        return {
            "program_bound": self._actions.feedback is self._feedback,
            "pid": os.getpid(),
            "body_samples": self._body_ticks,
            "body_targets": self._targets,
            "pickup_decisions": self._decisions,
            "phase": run.program.phase if run else None,
            "shaft_age_s": now - captured if captured is not None else None,
            "clock_drift_s": time.time() - now - self._origin,
            "sensor_clock_offset_ns": self._sensor_clock.offset_ns if self._sensor_clock else None,
            "age_range_s": (self._min_age, self._max_age) if captured is not None else None,
            "shaft_samples": samples,
            "shaft_age_by_hand_s": tuple(now - s.captured if s else None for s in (left, right)),
            "shaft_skew_s": left.motor.ts - right.motor.ts if left and right else None,
            "shaft_position_rad": tuple(s.motor.position[0] if s else None for s in (left, right)),
            "shaft_effort_nm": tuple(s.motor.effort[0] if s else None for s in (left, right)),
            "pumps_packed_loose_height": self._latest_count,
            "candidate_sha256": self.config.packing_sha256,
            "paired_shafts": self._paired,
            "views": self._views,
            "last_rejection": self._rejection,
        }
