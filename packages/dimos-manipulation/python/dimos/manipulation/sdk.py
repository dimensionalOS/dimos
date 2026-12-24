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

"""Client-only conveniences for sequential arm motion over manipulation RPCs."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import math
import threading
import time
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dimos.manipulation.grasp_verification import GraspVerificationConfig, await_gripper_settle
from dimos.manipulation.manipulation_spec import (
    CommandResult,
    ExecutionResult,
    ExecutionStatus,
    ManipulationSpec,
    MoveResult,
    PlanningGroupInfo,
    PlanningGroupState,
    PlanResult,
)
from dimos.manipulation.planning.groups.utils import joint_state_to_ordered_positions
from dimos.manipulation.planning.spec.models import PlanningGroupID
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.JointState import JointState

if TYPE_CHECKING:
    from dimos.porcelain.dimos import Dimos

# How long a gripper call waits for the jaw to stop, seconds.
GRIPPER_TIMEOUT_S = 15.0
# Time between jaw readings, seconds; the jaw is still when a reading moves under 0.005 of travel.
GRIPPER_POLL_S = 0.1
# A jaw that has not moved this long after a command is already where it stops, seconds.
GRIPPER_BLOCKED_AFTER_S = 0.5
# Openings closer than this are the same opening, as a fraction of travel.
GRIPPER_STILL = 0.005
# Time between the two readings that tell a resting jaw from a moving one, seconds.
GRIPPER_REST_S = 0.02


class MotionError(RuntimeError):
    """An SDK action failed; the original RPC result is available as ``result``.

    A timeout or uncertain outcome does not imply that motion has stopped.
    """

    def __init__(
        self,
        operation: str,
        result: PlanResult | ExecutionResult | MoveResult | CommandResult,
    ) -> None:
        self.operation = operation
        self.result = result
        super().__init__(f"{operation}: {result}")


class PlannedMotion:
    """A validated pending plan and the operation to report if execution fails."""

    def __init__(self, operation: str, result: PlanResult) -> None:
        if not result.succeeded or result.plan is None:
            raise MotionError(operation, result)
        self.operation = operation
        self.plan_id = result.plan.plan_id

    def require_completed(self, result: ExecutionResult) -> ExecutionResult:
        if result.status is not ExecutionStatus.COMPLETED:
            raise MotionError(self.operation, result)
        return result


@dataclass(frozen=True)
class _JawCommand:
    """The last gripper command, with the target it replaced and the opening it was sent at."""

    target: float
    previous: float | None
    before: float | None


def _vector(values: ArrayLike, size: int, name: str) -> NDArray[np.float64]:
    if np.iscomplexobj(values):
        raise ValueError(f"{name} must contain real numbers")
    vector = np.asarray(values, dtype=np.float64)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must contain {size} finite values in a one-dimensional sequence")
    return vector


class Arm:
    """A selected arm, borrowing a motion RPC proxy without owning its lifecycle.

    Use ``from_app`` for discovery. Moves block until physical completion and
    raise ``MotionError`` on failure. The plan methods leave a trajectory pending
    for explicit execution through ``rpc``. The runtime has one shared
    pending plan and execution, so use one motion-commanding client per module.
    """

    def __init__(self, rpc: ManipulationSpec, info: PlanningGroupInfo) -> None:
        self.rpc = rpc
        self.info = info
        self._jaw: _JawCommand | None = None

    @classmethod
    def from_app(
        cls,
        app: Dimos,
        *,
        group: PlanningGroupID | None = None,
        instance_name: str | None = None,
    ) -> Arm:
        """Select the unique pose-capable group, or an explicit group and module.

        Discovery does not start a runtime or command motion. Gripperless arms
        are eligible. Missing or ambiguous selections raise ``ValueError``.
        """
        rpc = app.find_module_by_spec(ManipulationSpec, instance_name=instance_name)
        groups = rpc.list_planning_groups()
        matches = [
            info
            for info in groups
            if info.tip_frame is not None and (group is None or info.id == group)
        ]
        if len(matches) != 1:
            available = [info.id for info in groups if info.tip_frame is not None]
            raise ValueError(
                f"Expected one pose-capable group for {group!r}; "
                f"available arms: {available}; all group IDs: {[info.id for info in groups]}"
            )
        return cls(rpc, matches[0])

    def state(self) -> PlanningGroupState:
        """Read the selected group's state, including available joint presets."""
        state = self.rpc.get_state().groups.get(self.info.id)
        if state is None:
            raise RuntimeError(f"State is unavailable for arm {self.info.id!r}")
        return state

    def joints(self) -> NDArray[np.float64]:
        """Read a fresh position array in ``info.joint_names`` order."""
        joints = self.state().joints
        if joints is None:
            raise RuntimeError(f"Joint state is unavailable for arm {self.info.id!r}")
        return joint_state_to_ordered_positions(joints, joint_names=self.info.joint_names).copy()

    def pose(self) -> PoseStamped:
        """Read the current end-effector pose; raise if telemetry is unavailable."""
        pose = self.state().end_effector_pose
        if pose is None:
            raise RuntimeError(f"End-effector pose is unavailable for arm {self.info.id!r}")
        return pose

    def move_joints(
        self,
        positions: ArrayLike,
        *,
        speed_scale: float | None = None,
        timeout: float | None = None,
    ) -> ExecutionResult:
        """Plan and move to positions in group joint order; angular units are radians."""
        return self._execute(self.plan_joints(positions, speed_scale=speed_scale), timeout)

    def plan_joints(
        self, positions: ArrayLike, *, speed_scale: float | None = None
    ) -> PlannedMotion:
        values = _vector(positions, len(self.info.joint_names), "positions")
        target = JointState(name=list(self.info.joint_names), position=values.tolist())
        return self._plan_joint_target("move_joints", target, speed_scale)

    def _plan_joint_target(
        self, operation: str, target: JointState, speed_scale: float | None
    ) -> PlannedMotion:
        plan = self.rpc.plan_to_joints({self.info.id: target}, speed_scale=speed_scale)
        return PlannedMotion(operation, plan)

    def move_pose(
        self,
        position: ArrayLike,
        *,
        orientation: ArrayLike | None = None,
        speed_scale: float | None = None,
        timeout: float | None = None,
    ) -> ExecutionResult:
        """Plan and move to world XYZ in metres, with optional XYZW orientation.

        Omitting orientation preserves the current end-effector orientation.
        This targets an endpoint; use ``move_linear`` for a straight translation.
        """
        plan = self.plan_pose(position, orientation=orientation, speed_scale=speed_scale)
        return self._execute(plan, timeout)

    def plan_pose(
        self,
        position: ArrayLike,
        *,
        orientation: ArrayLike | None = None,
        speed_scale: float | None = None,
    ) -> PlannedMotion:
        xyz = _vector(position, 3, "position")
        rotation = (
            self.pose().orientation
            if orientation is None
            else Quaternion(_vector(orientation, 4, "orientation"))
        )
        if math.hypot(*rotation.to_tuple()) == 0.0:
            raise ValueError("orientation must have nonzero norm")
        target = PoseStamped(frame_id="world", position=xyz, orientation=rotation)
        plan = self.rpc.plan_to_poses({self.info.id: target}, speed_scale=speed_scale)
        return PlannedMotion("move_pose", plan)

    def _execute(self, plan: PlannedMotion, timeout: float | None) -> ExecutionResult:
        result = self.rpc.execute(blocking=True, timeout=timeout, plan_id=plan.plan_id)
        return plan.require_completed(result)

    def plan_linear(self, dx: float, dy: float, dz: float) -> PlannedMotion:
        delta = _vector((dx, dy, dz), 3, "delta")
        result = self.rpc.move_linear(
            dx=float(delta[0]),
            dy=float(delta[1]),
            dz=float(delta[2]),
            planning_group=self.info.id,
            plan_only=True,
        )
        return PlannedMotion("move_linear", result.plan)

    def move_linear(
        self,
        dx: float = 0.0,
        dy: float = 0.0,
        dz: float = 0.0,
        *,
        check_collision: bool = True,
        speed_scale: float | None = None,
        timeout: float | None = None,
    ) -> MoveResult:
        """Execute the existing world-frame translation primitive, in metres.

        Collision checking is on by default, matching the RPC.
        """
        delta = _vector((dx, dy, dz), 3, "delta")
        result = self.rpc.move_linear(
            dx=float(delta[0]),
            dy=float(delta[1]),
            dz=float(delta[2]),
            planning_group=self.info.id,
            check_collision=check_collision,
            speed_scale=speed_scale,
            blocking=True,
            timeout=timeout,
        )
        if (
            not result.plan.succeeded
            or result.execution is None
            or result.execution.status is not ExecutionStatus.COMPLETED
        ):
            raise MotionError("move_linear", result)
        return result

    def cancel(self) -> ExecutionResult:
        """Cancel work, raising if the stop is not confirmed. Does not clear hardware errors."""
        result = self.rpc.cancel()
        if result.status not in {
            ExecutionStatus.COMPLETED,
            ExecutionStatus.ABORTED,
            ExecutionStatus.NO_EXECUTION,
        }:
            raise MotionError("cancel", result)
        return result

    def set_gripper_position(
        self, position: float, *, timeout: float = GRIPPER_TIMEOUT_S
    ) -> CommandResult:
        """Move the gripper to ``position`` (0 closed, 1 open) and return once the jaw stopped.

        The jaw has stopped when its measured opening reaches ``position`` or holds
        still short of it, as when it closes on an object. Raises ``MotionError``
        with a ``TIMED_OUT`` result if it is still moving after ``timeout`` seconds.
        """
        wait = self.start_gripper(position, timeout=timeout)
        return wait()

    def start_gripper(
        self,
        position: float,
        *,
        timeout: float = GRIPPER_TIMEOUT_S,
        stop: threading.Event | None = None,
    ) -> Callable[[], CommandResult]:
        """Send the target and return a function that waits for the jaw to settle.

        Setting ``stop`` keeps an unsent target from going out and ends the wait. Both
        raise ``MotionError`` with an ``ABORTED`` result. ``hold_gripper`` stops the jaw.
        """
        if not math.isfinite(position) or not 0.0 <= position <= 1.0:
            raise ValueError("Gripper position must be finite and between 0 and 1")
        if not self.info.has_gripper:
            raise ValueError(f"Arm {self.info.id!r} has no gripper")
        if not math.isfinite(timeout):
            raise ValueError("Gripper timeout must be finite")
        verification = GraspVerificationConfig(timeout=timeout, poll_interval=GRIPPER_POLL_S)
        before = self.state().gripper_position
        aborted = ExecutionResult(ExecutionStatus.ABORTED, "the gripper call was stopped")
        if stop is not None and stop.is_set():
            raise MotionError("set_gripper_position", aborted)
        result = self._command_jaw("set_gripper_position", position, before)

        def wait() -> CommandResult:
            settle = await_gripper_settle(
                lambda: self.state().gripper_position,
                position,
                verification,
                blocked_after=GRIPPER_BLOCKED_AFTER_S,
                before=before,
                stop=stop,
            )
            if not settle.settled:
                if stop is not None and stop.is_set():
                    raise MotionError("set_gripper_position", aborted)
                raise MotionError(
                    "set_gripper_position",
                    ExecutionResult(
                        ExecutionStatus.TIMED_OUT,
                        f"jaw still moving after {timeout} s, last opening {settle.position}",
                    ),
                )
            return result

        return wait

    def _command_jaw(self, operation: str, target: float, before: float | None) -> CommandResult:
        replaced = self._jaw
        # Kept if the reply is lost, since the controller may have latched the target.
        self._jaw = _JawCommand(target, None if replaced is None else replaced.target, before)
        result = self.rpc.set_gripper_position(target, planning_group=self.info.id)
        if not result.succeeded:
            self._jaw = replaced
            raise MotionError(operation, result)
        return result

    def _opening(self) -> float:
        opening = self.state().gripper_position
        if opening is None:
            raise RuntimeError(f"Gripper position is unavailable for arm {self.info.id!r}")
        return opening

    def _jaw_moved(self, opening: float) -> bool:
        before = None if self._jaw is None else self._jaw.before
        return before is None or abs(opening - before) > GRIPPER_STILL

    def gripper_at_rest(self) -> bool:
        """Whether the jaw has moved on its last command and then stopped by itself."""
        opening = self._opening()
        if not self._jaw_moved(opening):
            return False
        time.sleep(GRIPPER_REST_S)
        return abs(self._opening() - opening) <= GRIPPER_STILL

    def hold_gripper(self) -> CommandResult:
        """Stop the jaw at its measured opening, which also ends its squeeze on an object.

        A jaw that has not moved on its last command gets the target before it back
        instead, so an object it already held stays gripped.
        """
        opening = target = self._opening()
        if self._jaw is not None and self._jaw.previous is not None:
            if not self._jaw_moved(opening):
                target = self._jaw.previous
        # The jaw can read slightly past either end of its travel.
        return self._command_jaw("hold_gripper", min(max(target, 0.0), 1.0), opening)

    def open_gripper(self, *, timeout: float = GRIPPER_TIMEOUT_S) -> CommandResult:
        """Open the gripper fully; see ``set_gripper_position``."""
        return self.set_gripper_position(1.0, timeout=timeout)

    def close_gripper(self, *, timeout: float = GRIPPER_TIMEOUT_S) -> CommandResult:
        """Close the gripper, onto an object if one is in the jaw; see ``set_gripper_position``."""
        return self.set_gripper_position(0.0, timeout=timeout)

    def home(
        self, *, speed_scale: float | None = None, timeout: float | None = None
    ) -> ExecutionResult:
        """Move to the configured home preset, shared with Viser."""
        return self.move_to_preset("home", speed_scale=speed_scale, timeout=timeout)

    def move_to_preset(
        self,
        name: str,
        *,
        speed_scale: float | None = None,
        timeout: float | None = None,
    ) -> ExecutionResult:
        """Move to an existing preset; fetch fresh values on every call."""
        return self._execute(self.plan_preset(name, speed_scale=speed_scale), timeout)

    def plan_preset(self, name: str, *, speed_scale: float | None = None) -> PlannedMotion:
        presets = self.state().joint_presets
        if name not in presets:
            raise ValueError(f"Unknown joint preset {name!r}; available: {sorted(presets)}")
        return self._plan_joint_target(f"move_to_preset({name!r})", presets[name], speed_scale)
