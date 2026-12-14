# Copyright 2025-2026 Dimensional Inc.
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

"""Joint trajectory task for the ControlCoordinator.

Passive trajectory execution - called by coordinator each tick.
Unlike JointTrajectoryController which owns a thread, this task
is compute-only and relies on the coordinator for timing.

A trajectory may carry :class:`TrajectoryGuards`: stop rules checked against the
measured joints every tick (reached, stalled, contact, a watched joint leaving its
band), with an optional press past the end. Without guards a trajectory completes
when its last point has been commanded, whatever the joints read.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from enum import Enum, auto
import math
from typing import TYPE_CHECKING, Annotated, Any

from pydantic import BeforeValidator, ConfigDict, Field, model_validator
from pydantic.dataclasses import dataclass as pydantic_dataclass

from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState, TrajectoryStatus
from dimos.protocol.service.spec import BaseConfig
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.control.coordinator import TaskConfig

logger = setup_logger()

JOINT_TRAJECTORY_TASK_NAME = "joint_trajectory"


def joint_trajectory_task(
    joint_names: Sequence[str],
    priority: int = 10,
    start_position_tolerance: float = 0.05,
    velocity_limits: Mapping[str, float] | None = None,
    sample_ahead: bool = False,
) -> TaskConfig:
    """Build the coordinator's single canonical joint-trajectory task.

    Args:
        joint_names: Every joint a trajectory may move.
        priority: Arbitration priority.
        start_position_tolerance: Largest gap between a joint and a trajectory's first point.
        velocity_limits: Fastest each joint's command may move (rad/s or m/s), by joint;
            None: 1 per joint. Give a robot's planning limits so planned trajectories are
            not slowed down.
        sample_ahead: Command each tick where the trajectory is one tick later (see
            ``JointTrajectoryTaskConfig``); for a lockstep coordinator.
    """
    # The coordinator imports this module to recognize the canonical JTT.
    from dimos.control.coordinator import TaskConfig

    params: dict[str, Any] = {"start_position_tolerance": start_position_tolerance}
    if velocity_limits is not None:
        params["velocity_limits"] = dict(velocity_limits)
    if sample_ahead:
        params["sample_ahead"] = True
    return TaskConfig(
        name=JOINT_TRAJECTORY_TASK_NAME,
        type="trajectory",
        joint_names=list(joint_names),
        priority=priority,
        params=params,
    )


class TrajectoryExecutionStatus(Enum):
    """Semantic outcome of a trajectory execution request."""

    ACCEPTED = auto()
    NO_TRAJECTORY_TASK = auto()
    INVALID_TRAJECTORY = auto()
    START_STATE_UNAVAILABLE = auto()
    START_STATE_MISMATCH = auto()
    ALREADY_EXECUTING = auto()
    ESTOPPED = auto()


@dataclass(frozen=True)
class TrajectoryExecutionResult:
    """Result returned by the coordinator trajectory execution RPC."""

    status: TrajectoryExecutionStatus
    message: str = ""


class TrajectoryCancellationStatus(Enum):
    """Semantic outcome of a trajectory cancellation request."""

    CANCELLED = auto()
    ALREADY_STOPPED = auto()
    NO_TRAJECTORY_TASK = auto()
    UNCERTAIN = auto()


@dataclass(frozen=True)
class TrajectoryCancellationResult:
    """Result returned by the coordinator trajectory cancellation RPC."""

    status: TrajectoryCancellationStatus
    message: str = ""

    @property
    def safe(self) -> bool:
        """Return whether cancellation reached a deterministic coordinator state."""
        return self.status is not TrajectoryCancellationStatus.UNCERTAIN

    @property
    def cancelled(self) -> bool:
        """Return whether an active trajectory was cancelled."""
        return self.status is TrajectoryCancellationStatus.CANCELLED


class StopReason(str, Enum):
    """How a guarded motion ended.

    ``REACHED``, ``COMPLETED`` and an expected ``CONTACT`` end it well; ``STALLED``,
    ``SHORT``, an unexpected ``CONTACT`` and ``WATCH`` abort it. ``DROPPED`` is a ``WATCH``
    stop the manipulation layer recognizes as a held object slipping out of the gripper.
    """

    REACHED = "reached"
    COMPLETED = "completed"
    CONTACT = "contact"
    STALLED = "stalled"
    SHORT = "short"
    WATCH = "watch"
    DROPPED = "dropped"


_GuardTolerance = Annotated[float, Field(ge=0.0, allow_inf_nan=False)]


class TrajectoryGuards(BaseConfig):
    """Stop rules for one trajectory, checked against the measured joints every tick.

    Every rule is off unless set. Ticks count coordinator ticks: robot readings on a
    lockstep coordinator, ``1 / tick_rate`` seconds on the wall clock. A guard stop sends
    no command that tick, so the joints hold the last one. The task then reports the stop
    (``JointTrajectoryTask.get_guard_stop``): ``COMPLETED`` for ``reached``, ``completed``
    and ``contact`` when contact is expected, ``ABORTED`` for ``stalled``, ``short``,
    unexpected ``contact`` and ``watch``.

    Attributes:
        reach_tolerance: After the last point is commanded, the trajectory is ``reached``
            once every joint reads within this of it (rad or m); meanwhile it keeps
            commanding the last point, for at most ``settle_ticks`` ticks, then stops as
            ``short``. None: it ends (``completed``) as soon as the last point is commanded.
        settle_ticks: Ticks the joints get to settle onto the last point.
        stall_ticks: Consecutive ticks in which the joints barely move (weighted travel
            since the previous tick below ``progress_epsilon``) while the command is ahead
            of them (weighted gap above ``progress_epsilon``) that stop the trajectory as
            ``stalled``. 0: off.
        progress_epsilon: Weighted travel (or gap) that counts as moving (or ahead).
        weights: Weight of each joint's travel, by joint name; unnamed joints weigh 1.
        contact_tolerance: A joint reading farther than this from the previous tick's
            command, for ``contact_ticks`` consecutive ticks, stops the trajectory as
            ``contact``. None: off.
        contact_ticks: See ``contact_tolerance``.
        expect_contact: Stopping against something is the goal (pressing, placing):
            ``contact``, ``stalled`` and ``short`` then complete the trajectory, as
            ``contact``, instead of aborting it.
        push_ticks: After the trajectory completes, keep commanding its last point for
            this many more ticks: press on past a contact.
        watch: Joints the coordinator reads (not only the trajectory's) by name, each with
            the band ``(low, high)`` its reading must stay in, e.g. a gripper holding an
            object. Out of it for ``watch_ticks`` consecutive ticks stops the trajectory as
            ``watch``.
        watch_ticks: See ``watch``.
    """

    model_config = ConfigDict(frozen=True)

    reach_tolerance: _GuardTolerance | None = None
    settle_ticks: int = Field(default=8, ge=0)
    stall_ticks: int = Field(default=0, ge=0)
    progress_epsilon: _GuardTolerance = 5e-4
    weights: dict[str, _GuardTolerance] = Field(default_factory=dict)
    contact_tolerance: _GuardTolerance | None = None
    contact_ticks: int = Field(default=2, ge=1)
    expect_contact: bool = False
    push_ticks: int = Field(default=0, ge=0)
    watch: dict[str, tuple[float, float]] = Field(default_factory=dict)
    watch_ticks: int = Field(default=2, ge=1)

    @model_validator(mode="after")
    def _validate_watch(self) -> TrajectoryGuards:
        for name, (low, high) in self.watch.items():
            if not (math.isfinite(low) and math.isfinite(high)) or low > high:
                raise ValueError(f"watch band of {name!r} must be finite and ordered")
        return self


@dataclass(frozen=True)
class GuardStop:
    """How the last guarded trajectory stopped.

    Attributes:
        reason: Which rule stopped it.
        succeeded: Whether it ended well (the trajectory COMPLETED rather than ABORTED).
        end_positions: The trajectory's and the watched joints' readings at the stop.
        tripped: The watched joints out of their band at the stop (a ``watch`` stop).
    """

    reason: StopReason
    succeeded: bool
    end_positions: dict[str, float]
    tripped: tuple[str, ...] = ()


def _outside_bands(state: CoordinatorState, bands: Mapping[str, tuple[float, float]]) -> list[str]:
    """The joints that read outside their band (or not at all)."""
    readings = {name: state.joints.get_position(name) for name in bands}
    return [
        name
        for name, (low, high) in bands.items()
        if (value := readings[name]) is None or not low <= value <= high
    ]


def _to_joint_names(value: Sequence[str]) -> tuple[str, ...]:
    return tuple(value)


@pydantic_dataclass(
    frozen=True,
    config=ConfigDict(extra="forbid", validate_default=True),
)
class JointTrajectoryTaskConfig:
    """Configuration for trajectory task.

    Attributes:
        joint_names: List of joint names this task controls
        priority: Priority for arbitration (higher wins)
        start_position_tolerance: Maximum difference between current joint
            position and the first trajectory point.
        velocity_limits: Optional positive velocity limit for every configured
            joint. Defaults to 1 rad/s per joint.
        sample_ahead: Command each tick the trajectory's point one tick later
            (``t + dt``): where the joints should be when the next reading comes. For a
            lockstep coordinator, whose robot moves only when commanded and reports the
            command's effect at the next tick; otherwise its first tick commands the start
            point and wastes a robot step.
    """

    joint_names: Annotated[
        tuple[Annotated[str, Field(min_length=1)], ...],
        BeforeValidator(_to_joint_names),
    ] = Field(min_length=1)
    priority: int = Field(default=10, strict=True)
    start_position_tolerance: float = Field(
        default=0.05,
        ge=0.0,
        allow_inf_nan=False,
    )
    velocity_limits: dict[str, float] | None = None
    sample_ahead: bool = False


@dataclass
class _TrajectoryRun:
    trajectory: JointTrajectory
    start_time: float | None = None
    guards: TrajectoryGuards | None = None
    # Guard bookkeeping: commands sent, the readings and command of the previous tick.
    ticks: int = 0
    last_reading: dict[str, float] | None = None
    last_command: dict[str, float] = field(default_factory=dict)
    # Joints whose last point has been commanded; all of them: the run is at its end.
    at_final: set[str] = field(default_factory=set)
    still: int = 0
    off_track: int = 0
    outside: int = 0
    settling: int = 0
    # Pressing on after a successful end: the reason it ended, and ticks left.
    success: StopReason | None = None
    push_left: int = 0

    @property
    def ended(self) -> bool:
        """Every joint's last point has been commanded."""
        return len(self.at_final) == len(self.trajectory.joint_names)

    def final(self, joint_name: str) -> float:
        index = self.trajectory.joint_names.index(joint_name)
        return float(self.trajectory.points[-1].positions[index])


class JointTrajectoryTask(BaseControlTask):
    """Passive trajectory execution task.

    Unlike JointTrajectoryController which owns a thread, this task
    is called by the coordinator at each tick.

    State Machine:
        IDLE ──execute()──► EXECUTING ──done──► COMPLETED
          ▲                     │                    │
          │                  cancel()             reset()
          │                     ▼                    │
          └─────reset()───── ABORTED ◄──────────────┘

    Example:
        >>> task = JointTrajectoryTask(
        ...     config=JointTrajectoryTaskConfig(
        ...         joint_names=["left/joint1", "left/joint2"],
        ...         priority=10,
        ...     ),
        ... )
        >>> coordinator.add_task(task)
        >>> task.execute(my_trajectory, current_positions)
    """

    def __init__(self, config: JointTrajectoryTaskConfig) -> None:
        """Initialize trajectory task.

        Args:
            config: Task configuration
        """
        self._name = JOINT_TRAJECTORY_TASK_NAME
        self._config = config
        self._joint_names = frozenset(config.joint_names)
        self._joint_names_list = list(config.joint_names)

        # State machine
        self._state = TrajectoryState.IDLE
        self._trajectory: JointTrajectory | None = None
        self._motions: dict[str, tuple[_TrajectoryRun, int]] = {}
        self._commanded_positions: dict[str, float] = {}
        # Opt-in streamed controller jogs expire on this robot-side clock.
        # RPC trajectories and ordinary finite position goals keep their semantics.
        self._stream_deadlines: dict[str, float] = {}
        self._start_time: float = 0.0
        self._pending_start: bool = False  # Defer start time to first compute()
        self._last_duration: float = 0.0
        self._last_elapsed: float = 0.0
        # While set, trajectories are refused. Set and cleared by set_estop.
        self._estopped = False
        # How the last guarded trajectory stopped.
        self._guard_stop: GuardStop | None = None

        configured_limits = config.velocity_limits
        if configured_limits is None:
            self._velocity_limits = {name: 1.0 for name in config.joint_names}
        else:
            if set(configured_limits) != self._joint_names:
                raise ValueError("velocity_limits must name every configured trajectory joint")
            if any(
                not math.isfinite(value) or value <= 0.0 for value in configured_limits.values()
            ):
                raise ValueError("velocity_limits must be finite and positive")
            self._velocity_limits = dict(configured_limits)

        logger.info(
            f"JointTrajectoryTask {self._name} initialized for joints: {config.joint_names}"
        )

    def claim(self) -> ResourceClaim:
        """Declare resource requirements."""
        return ResourceClaim(
            joints=self._joint_names,
            priority=self._config.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def on_joint_command(self, msg: JointState, t_now: float) -> bool:
        """Convert streamed joint positions into a velocity-bounded trajectory target."""
        guarded = msg.frame_id == "dimos/guarded-joint"
        if guarded and not msg.position and len(msg.name) == len(msg.velocity):
            if not msg.name or any(value != 0.0 for value in msg.velocity):
                return False
            for name in msg.name:
                if name in self._stream_deadlines:
                    self._stream_deadlines[name] = t_now
            return True
        if not msg.position or len(msg.name) != len(msg.position):
            return False
        selected = [
            (name, position)
            for name, position in zip(msg.name, msg.position, strict=True)
            if name in self._joint_names
        ]
        if not selected:
            return False
        trajectory = JointTrajectory(
            joint_names=[name for name, _ in selected],
            points=[TrajectoryPoint(positions=[position for _, position in selected])],
        )
        accepted = self.execute(trajectory, {}).status is TrajectoryExecutionStatus.ACCEPTED
        if accepted and guarded:
            self._stream_deadlines.update((name, t_now + 0.4) for name, _ in selected)
        return accepted

    def is_active(self) -> bool:
        """Check if task should run this tick."""
        return self._state == TrajectoryState.EXECUTING

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        """Compute trajectory output for this tick.

        CRITICAL: Uses state.t_now for timing, NOT time.time()!

        Args:
            state: Current coordinator state

        Returns:
            JointCommandOutput with positions, or None if not executing
        """
        if not self._motions:
            return None

        self._check_guards(state)
        if not self._motions:
            # Guards stopped everything: nothing to send, the joints hold the last command.
            self._complete_if_done()
            self._commanded_positions.clear()
            return None

        output_names = [name for name in self._joint_names_list if name in self._motions]
        for joint_name, (run, index) in list(self._motions.items()):
            deadline = self._stream_deadlines.get(joint_name)
            if deadline is not None and state.t_now >= deadline:
                # Hold the current reading, never the old jog's future target.
                position = state.joints.get_position(joint_name)
                if position is not None and math.isfinite(position):
                    self._commanded_positions[joint_name] = position
                del self._motions[joint_name]
                del self._stream_deadlines[joint_name]
                continue
            if run.start_time is None:
                run.start_time = state.t_now
                if run.trajectory is self._trajectory:
                    self._start_time = state.t_now
                    self._pending_start = False
            elapsed = max(0.0, state.t_now - run.start_time)
            if self._config.sample_ahead:
                elapsed += max(0.0, state.dt)
            self._last_elapsed = max(self._last_elapsed, elapsed)
            if run.success is not None:
                desired = run.final(joint_name)  # pressing on past the end
            else:
                desired = run.trajectory.sample(elapsed)[0][index]
            current = self._commanded_positions.get(joint_name)
            if current is None:
                current = state.joints.get_position(joint_name)
                if current is None or not math.isfinite(current):
                    continue
            max_delta = self._velocity_limits[joint_name] * max(0.0, state.dt)
            delta = max(-max_delta, min(max_delta, desired - current))
            commanded = current + delta
            self._commanded_positions[joint_name] = commanded

            run.last_command[joint_name] = commanded

            final_position = run.trajectory.points[-1].positions[index]
            # Within float noise of the end (robot stamps are sums of steps) is the end.
            nominal_complete = elapsed >= run.trajectory.duration - 1e-9
            reached = math.isclose(commanded, final_position, abs_tol=1e-9)
            if nominal_complete and reached and run.guards is not None:
                # A guarded run ends when its guards say so, at a later tick.
                run.at_final.add(joint_name)
            elif nominal_complete and reached:
                del self._motions[joint_name]
                self._stream_deadlines.pop(joint_name, None)

        for run in self._guarded_runs():
            run.ticks += 1
            if run.success is not None:
                run.push_left -= 1
            elif run.ended and run.guards is not None and run.guards.reach_tolerance is None:
                # Done on the command alone: stop at the next tick, on what it reads.
                run.success, run.push_left = StopReason.COMPLETED, run.guards.push_ticks

        self._complete_if_done()

        emitted_names = [name for name in output_names if name in self._commanded_positions]
        if not emitted_names:
            return None
        output = JointCommandOutput(
            joint_names=emitted_names,
            positions=[self._commanded_positions[name] for name in emitted_names],
            mode=ControlMode.SERVO_POSITION,
        )
        # Emit the final command, then forget joints we no longer control.
        # Another task may move them before the next execution.
        self._commanded_positions = {
            name: position
            for name, position in self._commanded_positions.items()
            if name in self._motions
        }
        return output

    def _complete_if_done(self) -> None:
        if not self._motions and self._state == TrajectoryState.EXECUTING:
            self._state = TrajectoryState.COMPLETED
            self._trajectory = None
            self._pending_start = False
            logger.info("Trajectory completed", task_name=self._name)

    def _guarded_runs(self) -> list[_TrajectoryRun]:
        """The active runs that carry guards, each once."""
        runs = {id(run): run for run, _index in self._motions.values() if run.guards is not None}
        return list(runs.values())

    def _check_guards(self, state: CoordinatorState) -> None:
        """Stop guarded runs on what the joints read now, before this tick's commands."""
        for run in self._guarded_runs():
            guards = run.guards
            assert guards is not None
            names = list(run.trajectory.joint_names)
            reading = {name: state.joints.get_position(name) for name in names}
            if any(value is None or not math.isfinite(value) for value in reading.values()):
                continue
            measured = {name: float(value) for name, value in reading.items() if value is not None}
            previous, run.last_reading = run.last_reading, measured
            if run.ticks == 0 or previous is None:
                continue  # nothing commanded yet to judge the joints against
            if guards.watch:
                tripped = _outside_bands(state, guards.watch)
                run.outside = run.outside + 1 if tripped else 0
                if run.outside >= guards.watch_ticks:
                    self._stop(run, StopReason.WATCH, state, success=False)
                    continue
            if run.success is not None:
                if run.push_left <= 0:
                    self._stop(run, run.success, state, success=True)
                continue
            weight = guards.weights
            command = run.last_command
            if guards.contact_tolerance is not None:
                off = any(
                    abs(command[name] - measured[name]) > guards.contact_tolerance
                    for name in names
                    if name in command
                )
                run.off_track = run.off_track + 1 if off else 0
                if run.off_track >= guards.contact_ticks:
                    self._blocked(run, StopReason.CONTACT, state)
                    continue
            if run.ended and guards.reach_tolerance is not None:
                gap = max(abs(run.final(name) - measured[name]) for name in names)
                if gap <= guards.reach_tolerance:
                    self._succeed(run, StopReason.REACHED, state)
                    continue
            if guards.stall_ticks:
                travel = sum(
                    weight.get(name, 1.0) * abs(measured[name] - previous[name]) for name in names
                )
                ahead = sum(
                    weight.get(name, 1.0) * abs(command[name] - measured[name])
                    for name in names
                    if name in command
                )
                still = travel < guards.progress_epsilon and ahead > guards.progress_epsilon
                run.still = run.still + 1 if still else 0
                if run.still >= guards.stall_ticks:
                    self._blocked(run, StopReason.STALLED, state)
                    continue
            if run.ended:
                run.settling += 1
                if run.settling > guards.settle_ticks:
                    self._blocked(run, StopReason.SHORT, state)

    def _blocked(self, run: _TrajectoryRun, reason: StopReason, state: CoordinatorState) -> None:
        assert run.guards is not None
        if run.guards.expect_contact:
            self._succeed(run, StopReason.CONTACT, state)
        else:
            self._stop(run, reason, state, success=False)

    def _succeed(self, run: _TrajectoryRun, reason: StopReason, state: CoordinatorState) -> None:
        """End a run well, after pressing on for its push ticks."""
        assert run.guards is not None
        if run.guards.push_ticks > 0 and run.success is None:
            run.success = reason
            run.push_left = run.guards.push_ticks
            return
        self._stop(run, reason, state, success=True)

    def _stop(
        self, run: _TrajectoryRun, reason: StopReason, state: CoordinatorState, *, success: bool
    ) -> None:
        """End a guarded run: record how and where; a failure stops every motion."""
        assert run.guards is not None
        names = dict.fromkeys([*run.trajectory.joint_names, *run.guards.watch])
        readings = {name: state.joints.get_position(name) for name in names}
        self._guard_stop = GuardStop(
            reason=reason,
            succeeded=success,
            end_positions={name: float(v) for name, v in readings.items() if v is not None},
            tripped=tuple(_outside_bands(state, run.guards.watch))
            if reason is StopReason.WATCH
            else (),
        )
        if success:
            for joint_name in run.trajectory.joint_names:
                if self._motions.get(joint_name, (None, 0))[0] is run:
                    del self._motions[joint_name]
                    self._stream_deadlines.pop(joint_name, None)
            if run.trajectory is self._trajectory:
                self._trajectory = None
            logger.info("Guarded trajectory stopped", task_name=self._name, stop=reason.value)
            return
        self._state = TrajectoryState.ABORTED
        self._clear_active_trajectory()
        logger.info(
            "Guarded trajectory aborted", task_name=self._name, stop=reason.value, ticks=run.ticks
        )

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        """Handle preemption by higher-priority task.

        Args:
            by_task: Name of preempting task
            joints: Joints that were preempted
        """
        logger.warning(f"Trajectory {self._name} preempted by {by_task} on joints {joints}")
        # Abort if any of our joints were preempted
        if joints & self._joint_names:
            self._state = TrajectoryState.ABORTED
            self._clear_active_trajectory()

    def _clear_active_trajectory(self) -> None:
        """Clear stored trajectory-specific execution state."""
        self._trajectory = None
        self._motions.clear()
        self._stream_deadlines.clear()
        self._commanded_positions.clear()
        self._pending_start = False
        self._start_time = 0.0

    def _validate_trajectory(self, trajectory: JointTrajectory) -> bool:
        """Validate a trajectory before execution."""
        joint_names = list(trajectory.joint_names)
        if not joint_names:
            logger.warning("Trajectory for %s has empty joint names", self._name)
            return False
        if len(set(joint_names)) != len(joint_names):
            logger.warning("Trajectory for %s has duplicate joint names", self._name)
            return False
        unknown = [name for name in joint_names if name not in self._joint_names]
        if unknown:
            logger.warning("Trajectory for %s has unknown joints: %s", self._name, unknown)
            return False
        if not trajectory.points:
            logger.warning("Empty trajectory for %s", self._name)
            return False
        width = len(joint_names)
        previous_time: float | None = None
        for index, point in enumerate(trajectory.points):
            if len(point.positions) != width or len(point.velocities) != width:
                logger.warning("Trajectory point %d for %s has invalid width", index, self._name)
                return False
            if not all(math.isfinite(value) for value in point.positions):
                logger.warning(
                    "Trajectory point %d for %s has non-finite positions", index, self._name
                )
                return False
            if not all(math.isfinite(value) for value in point.velocities):
                logger.warning(
                    "Trajectory point %d for %s has non-finite velocities", index, self._name
                )
                return False
            if not math.isfinite(point.time_from_start):
                logger.warning("Trajectory point %d for %s has non-finite time", index, self._name)
                return False
            if index == 0 and point.time_from_start != 0.0:
                logger.warning("Trajectory for %s must start at t=0", self._name)
                return False
            if previous_time is not None and point.time_from_start <= previous_time:
                logger.warning("Trajectory for %s has non-increasing timestamps", self._name)
                return False
            previous_time = point.time_from_start
        if len(trajectory.points) > 1 and trajectory.duration <= 0.0:
            logger.warning("Trajectory for %s has nonpositive duration", self._name)
            return False
        return True

    def execute(
        self,
        trajectory: JointTrajectory,
        current_positions: Mapping[str, float],
        guards: TrajectoryGuards | None = None,
    ) -> TrajectoryExecutionResult:
        """Start executing a trajectory.

        Args:
            trajectory: Trajectory to execute
            current_positions: Authoritative positions from the coordinator.
            guards: Stop rules checked on the measured joints every tick; None runs the
                trajectory unguarded.

        Returns:
            Semantic execution acceptance result.
        """
        if self._state == TrajectoryState.FAULT:
            logger.warning(f"Cannot execute: {self._name} in FAULT state")
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.INVALID_TRAJECTORY,
                f"Trajectory task '{self._name}' is in FAULT state",
            )

        if self._estopped:
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.ESTOPPED,
                f"Trajectory task '{self._name}' is emergency-stopped",
            )

        if trajectory is None:
            logger.warning(f"Invalid trajectory for {self._name}")
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.INVALID_TRAJECTORY,
                "Trajectory is missing",
            )

        if not self._validate_trajectory(trajectory):
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.INVALID_TRAJECTORY,
                "Trajectory structure or joints are invalid",
            )
        if guards is not None and (
            unknown := sorted(set(guards.weights) - set(trajectory.joint_names))
        ):
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.INVALID_TRAJECTORY,
                f"guard weights name joints outside the trajectory: {unknown}",
            )

        first_positions = list(trajectory.points[0].positions)
        anchored = False
        if len(trajectory.points) > 1:
            for index, (joint_name, planned_position) in enumerate(
                zip(trajectory.joint_names, first_positions, strict=True)
            ):
                commanded_position = self._commanded_positions.get(joint_name)
                if commanded_position is not None:
                    first_positions[index] = commanded_position
                    anchored = True
                    continue
                current_position = current_positions.get(joint_name)
                if current_position is None or not math.isfinite(current_position):
                    return TrajectoryExecutionResult(
                        TrajectoryExecutionStatus.START_STATE_UNAVAILABLE,
                        f"Current position for joint '{joint_name}' is unavailable",
                    )
                error = abs(current_position - planned_position)
                if error > self._config.start_position_tolerance:
                    return TrajectoryExecutionResult(
                        TrajectoryExecutionStatus.START_STATE_MISMATCH,
                        f"Trajectory start for joint '{joint_name}' differs from current "
                        f"position by {error:.6f}",
                    )

        if anchored:
            trajectory = JointTrajectory(
                joint_names=list(trajectory.joint_names),
                points=[
                    TrajectoryPoint(
                        time_from_start=trajectory.points[0].time_from_start,
                        positions=first_positions,
                        velocities=list(trajectory.points[0].velocities),
                    ),
                    *trajectory.points[1:],
                ],
                timestamp=trajectory.timestamp,
            )

        run = _TrajectoryRun(trajectory, guards=guards)
        self._guard_stop = None
        for index, joint_name in enumerate(trajectory.joint_names):
            self._stream_deadlines.pop(joint_name, None)
            self._motions[joint_name] = (run, index)
            if len(trajectory.points) > 1 and joint_name not in self._commanded_positions:
                self._commanded_positions[joint_name] = current_positions[joint_name]
        self._trajectory = trajectory
        self._last_duration = trajectory.duration
        self._last_elapsed = 0.0
        self._pending_start = True  # Start time set on first compute()
        self._state = TrajectoryState.EXECUTING

        logger.info(
            f"Executing trajectory on {self._name}: "
            f"{len(trajectory.points)} points, duration={trajectory.duration:.3f}s"
        )
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    def cancel(self) -> TrajectoryCancellationResult:
        """Cancel current trajectory.

        Returns:
            Semantic cancellation result.
        """
        if self._state != TrajectoryState.EXECUTING:
            return TrajectoryCancellationResult(TrajectoryCancellationStatus.ALREADY_STOPPED)
        self._state = TrajectoryState.ABORTED
        self._clear_active_trajectory()
        logger.info(f"Trajectory {self._name} cancelled")
        return TrajectoryCancellationResult(TrajectoryCancellationStatus.CANCELLED)

    def set_estop(self, estopped: bool) -> None:
        """Emergency-stop the task, or clear it.

        Stopping cancels the trajectory being run and refuses new ones until
        cleared. Clearing does not resume the cancelled trajectory; the task
        stays idle until it is given a new one.

        Args:
            estopped: True to stop, False to clear.
        """
        self._estopped = estopped
        if estopped:
            self.cancel()

    def reset(self) -> bool:
        """Reset to idle state.

        Returns:
            True if reset, False if currently executing
        """
        if self._state == TrajectoryState.EXECUTING:
            logger.warning(f"Cannot reset {self._name} while executing")
            return False
        self._state = TrajectoryState.IDLE
        self._clear_active_trajectory()
        self._guard_stop = None
        logger.info(f"Trajectory {self._name} reset to IDLE")
        return True

    def get_state(self) -> TrajectoryState:
        """Get current state."""
        return self._state

    def get_progress(self, t_now: float) -> float:
        """Get execution progress (0.0 to 1.0).

        Args:
            t_now: Current coordinator time

        Returns:
            Progress as fraction, or 0.0 if not executing
        """
        if self._state != TrajectoryState.EXECUTING:
            return 0.0
        progress, _elapsed, _remaining = self._active_run_status(t_now)
        return progress

    def _active_run_status(self, t_now: float) -> tuple[float, float, float]:
        """Aggregate timing conservatively across every active trajectory run."""
        runs = {id(run): run for run, _index in self._motions.values()}.values()
        progresses: list[float] = []
        elapsed_times: list[float] = []
        remaining_times: list[float] = []
        for run in runs:
            elapsed = 0.0 if run.start_time is None else max(0.0, t_now - run.start_time)
            duration = run.trajectory.duration
            progress = 0.0 if duration <= 0.0 else min(1.0, elapsed / duration)
            progresses.append(progress)
            elapsed_times.append(elapsed)
            remaining_times.append(max(0.0, duration - elapsed))
        if not progresses:
            return 0.0, 0.0, 0.0
        return min(progresses), max(elapsed_times), max(remaining_times)

    def get_status(self, t_now: float) -> TrajectoryStatus:
        """Return a non-destructive snapshot of the current execution state."""

        if self._state == TrajectoryState.EXECUTING:
            progress, elapsed, remaining = self._active_run_status(t_now)
            return TrajectoryStatus(
                state=self._state,
                progress=progress,
                time_elapsed=elapsed,
                time_remaining=remaining,
            )
        completed = self._state == TrajectoryState.COMPLETED
        stop = self._guard_stop
        return TrajectoryStatus(
            state=self._state,
            progress=1.0 if completed else 0.0,
            time_elapsed=self._last_duration if completed else self._last_elapsed,
            time_remaining=0.0,
            error="" if stop is None or stop.succeeded else stop.reason.value,
        )

    def get_guard_stop(self) -> GuardStop | None:
        """How the last guarded trajectory stopped; None while it runs, or when the last
        trajectory was unguarded or ended otherwise (cancelled, preempted)."""
        return self._guard_stop


class JointTrajectoryTaskParams(BaseConfig):
    """Task-specific trajectory execution parameters."""

    start_position_tolerance: float = Field(
        default=0.05,
        ge=0.0,
        allow_inf_nan=False,
    )
    velocity_limits: dict[str, float] | None = None
    sample_ahead: bool = False


def create_task(cfg: Any) -> JointTrajectoryTask:
    if cfg.name != JOINT_TRAJECTORY_TASK_NAME:
        raise ValueError(
            f"trajectory task must be named {JOINT_TRAJECTORY_TASK_NAME!r}, got {cfg.name!r}"
        )
    params = JointTrajectoryTaskParams.model_validate(cfg.params)
    return JointTrajectoryTask(
        JointTrajectoryTaskConfig(
            joint_names=cfg.joint_names,
            priority=cfg.priority,
            start_position_tolerance=params.start_position_tolerance,
            velocity_limits=params.velocity_limits,
            sample_ahead=params.sample_ahead,
        ),
    )
