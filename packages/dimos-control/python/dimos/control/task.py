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

"""ControlTask protocol and types for the ControlCoordinator.

This module defines:
- Data types used by tasks and the coordinator (ResourceClaim, JointStateSnapshot, etc.)
- ControlTask protocol that all tasks must implement

Tasks are "passive" - they don't own threads. The coordinator calls
compute() at each tick, passing current state and time.

CRITICAL: Tasks must NEVER call time.time() directly.
Use the t_now passed in CoordinatorState.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, NamedTuple, Protocol, runtime_checkable

from dimos.control.components import JointName
from dimos.control.contract.keys import Interface
from dimos.core.clock import Clock

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.msgs.geometry_msgs.Pose import Pose
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
    from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
    from dimos.teleop.webxr.controller_types import Buttons


class ControlMode(Enum):
    """How a task's command values are meant: as positions, speeds or torques."""

    POSITION = "position"  # Planned position control (slower, smoother)
    SERVO_POSITION = "servo_position"  # High-freq joint position streaming (100Hz+)
    VELOCITY = "velocity"
    TORQUE = "torque"
    CARTESIAN = "cartesian"
    CARTESIAN_VELOCITY = "cartesian_velocity"
    MOTOR_COMMAND = "motor_command"


@dataclass(frozen=True)
class ResourceClaim:
    """Declares which joints a task wants to control.

    Used by the coordinator to determine resource ownership and
    resolve conflicts between competing tasks.

    Attributes:
        joints: Set of joint names this task wants to control.
                Example: frozenset({"left/joint1", "left/joint2"})
        priority: Priority level for conflict resolution. Higher wins.
                  Typical values: 10 (trajectory), 50 (WBC), 100 (safety)
        mode: Control mode (POSITION, VELOCITY, TORQUE)
    """

    joints: frozenset[JointName]
    priority: int = 0
    mode: ControlMode = ControlMode.POSITION

    def conflicts_with(self, other: ResourceClaim) -> bool:
        """Check if two claims compete for the same joints."""
        return bool(self.joints & other.joints)


@dataclass
class JointStateSnapshot:
    """Aggregated joint states from all hardware.

    Provides a unified view of all joint states across all hardware
    interfaces, indexed by fully-qualified joint name.

    Attributes:
        joint_positions: Joint name -> position (radians)
        joint_velocities: Joint name -> velocity (rad/s)
        joint_efforts: Joint name -> effort (Nm)
        timestamp: Unix timestamp when state was read
        joint_command_interfaces: Declared interfaces, available even when feedback is stale.
    """

    joint_positions: dict[JointName, float] = field(default_factory=dict)
    joint_velocities: dict[JointName, float] = field(default_factory=dict)
    joint_efforts: dict[JointName, float] = field(default_factory=dict)
    timestamp: float = 0.0
    joint_command_interfaces: dict[JointName, frozenset[Interface]] = field(default_factory=dict)

    def get_position(self, joint_name: JointName) -> float | None:
        """Get position for a specific joint."""
        return self.joint_positions.get(joint_name)

    def get_velocity(self, joint_name: JointName) -> float | None:
        """Get velocity for a specific joint."""
        return self.joint_velocities.get(joint_name)

    def get_effort(self, joint_name: JointName) -> float | None:
        """Get effort for a specific joint."""
        return self.joint_efforts.get(joint_name)


@dataclass
class SensorStateSnapshot:
    """The latest reading from every sensor a robot's connection module
    reports, such as its IMU (from the ``Imu`` messages it publishes).

    Looked up by sensor, then by reading: ``readings["g1/imu"]["qw"]``. A
    sensor's name is its robot and part, e.g. "g1/imu"; a reading is one
    number it reports, e.g. "qw". Cameras and lidar are not here; they have
    their own streams.
    """

    readings: dict[str, dict[str, float]] = field(default_factory=dict)


@dataclass
class CoordinatorState:
    """Complete state snapshot for tasks to read.

    Passed to each task's compute() method every tick. Contains
    all information a task needs to compute its output.

    CRITICAL: Tasks should use t_now for timing, never time.time()!

    Attributes:
        joints: Aggregated joint states from all robots
        t_now: Current tick time (time.perf_counter())
        dt: Time since last tick (seconds)
        sensors: Sensor readings from robots driven through connection
            modules. Empty when none reports a sensor.
    """

    joints: JointStateSnapshot
    t_now: float = 0.0  # Coordinator time (perf_counter) - USE THIS, NOT time.time()!
    dt: float = 0.0  # Time since last tick
    sensors: SensorStateSnapshot = field(default_factory=SensorStateSnapshot)


class MotorCommand(NamedTuple):
    """One joint pulled toward a target by a spring and slowed by a damper, plus extra torque.

    A field left as None means the same on every robot:

    - position: hold where the joint is measured, so the spring adds no force.
    - velocity: 0.
    - effort: no extra torque.
    - stiffness, damping: the robot's own configured values.

    Effort is torque added on top of whatever the robot already applies to
    hold up its own weight.
    """

    # Same order as contract.limits.PD_INTERFACES. The motor applies
    # torque = stiffness * (position - measured position)
    #        + damping * (velocity - measured velocity) + effort
    position: float | None = None  # target angle, rad
    velocity: float | None = None  # target speed, rad/s
    effort: float | None = None  # extra torque, Nm
    stiffness: float | None = None  # spring strength, Nm/rad
    damping: float | None = None  # damper strength, Nm·s/rad


@dataclass(frozen=True)
class PostArbitrationAction:
    """Tick-local publication requiring ownership of every listed joint."""

    required_joints: tuple[JointName, ...]
    publish: Callable[[], None]


@dataclass
class JointCommandOutput:
    """Joint-centric command output from a task.

    Commands are addressed by joint name, NOT by hardware ID.
    The coordinator routes commands to the appropriate hardware.

    This design enables:
    - WBC spanning multiple hardware interfaces
    - Partial joint ownership
    - Per-joint arbitration

    Attributes:
        joint_names: Which joints this command is for
        positions: Position commands (radians), or None
        velocities: Velocity commands (rad/s), or None
        efforts: Effort commands (Nm), or None
        mode: Control mode - must match which field is populated. MOTOR_COMMAND
            takes any of the five arrays; see MotorCommand for an unset one.
        stiffness: Spring strength per joint (Nm/rad), or None. MOTOR_COMMAND only.
        damping: Damper strength per joint (Nm·s/rad), or None. MOTOR_COMMAND only.
        post_arbitration: Optional publication to run only if its required joints win
    """

    joint_names: list[JointName]
    positions: list[float] | None = None
    velocities: list[float] | None = None
    efforts: list[float] | None = None
    mode: ControlMode = ControlMode.POSITION
    stiffness: list[float] | None = None
    damping: list[float] | None = None
    post_arbitration: PostArbitrationAction | None = None

    def __post_init__(self) -> None:
        """Validate that lengths match, a MOTOR_COMMAND output sets at least one
        array, and only a MOTOR_COMMAND output sets stiffness or damping."""
        n = len(self.joint_names)

        if self.positions is not None and len(self.positions) != n:
            raise ValueError(f"positions length {len(self.positions)} != joint_names length {n}")
        if self.velocities is not None and len(self.velocities) != n:
            raise ValueError(f"velocities length {len(self.velocities)} != joint_names length {n}")
        if self.efforts is not None and len(self.efforts) != n:
            raise ValueError(f"efforts length {len(self.efforts)} != joint_names length {n}")
        if self.stiffness is not None and len(self.stiffness) != n:
            raise ValueError(f"stiffness length {len(self.stiffness)} != joint_names length {n}")
        if self.damping is not None and len(self.damping) != n:
            raise ValueError(f"damping length {len(self.damping)} != joint_names length {n}")
        if self.mode is ControlMode.MOTOR_COMMAND:
            if (
                self.positions is None
                and self.velocities is None
                and self.efforts is None
                and self.stiffness is None
                and self.damping is None
            ):
                raise ValueError("a MOTOR_COMMAND output must set at least one array")
        elif self.stiffness is not None or self.damping is not None:
            raise ValueError(f"stiffness and damping are for MOTOR_COMMAND, not {self.mode.name}")

    def motor_command(self, i: int) -> MotorCommand:
        """The five numbers for ``joint_names[i]``, None where that array is unset."""
        return MotorCommand(
            self.positions[i] if self.positions is not None else None,
            self.velocities[i] if self.velocities is not None else None,
            self.efforts[i] if self.efforts is not None else None,
            self.stiffness[i] if self.stiffness is not None else None,
            self.damping[i] if self.damping is not None else None,
        )

    def get_values(self) -> list[float] | None:
        """Get the active values based on mode."""
        match self.mode:
            case ControlMode.POSITION | ControlMode.SERVO_POSITION:
                return self.positions
            case ControlMode.VELOCITY:
                return self.velocities
            case ControlMode.TORQUE:
                return self.efforts
            case _:
                return None


@runtime_checkable
class ControlTask(Protocol):
    """Protocol for passive tasks that run within the coordinator.

    Tasks are "passive" - they don't own threads. The coordinator
    calls compute() at each tick, passing current state and time.

    Lifecycle:
    1. Task is added to coordinator via add_task()
    2. Coordinator calls claim() to understand resource needs
    3. Each tick: is_active() → compute() → output merged via arbitration
    4. Task removed via remove_task() or transitions to inactive

    CRITICAL: Tasks must NEVER call time.time() directly.
    Use state.t_now passed to compute() for all timing.

    Example:
        >>> class MyTask:
        ...     @property
        ...     def name(self) -> str:
        ...         return "my_task"
        ...
        ...     def claim(self) -> ResourceClaim:
        ...         return ResourceClaim(
        ...             joints=frozenset(["left/joint1", "left/joint2"]),
        ...             priority=10,
        ...         )
        ...
        ...     def is_active(self) -> bool:
        ...         return self._executing
        ...
        ...     def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        ...         # Use state.t_now, NOT time.time()!
        ...         t_elapsed = state.t_now - self._start_time
        ...         positions = self._trajectory.sample(t_elapsed)
        ...         return JointCommandOutput(
        ...             joint_names=["left/joint1", "left/joint2"],
        ...             positions=positions,
        ...         )
        ...
        ...     def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        ...         print(f"Preempted by {by_task} on {joints}")
    """

    @property
    def name(self) -> str:
        """Unique identifier for this task instance.

        Used for logging, debugging, and task management.
        Must be unique across all tasks in the coordinator.
        """
        ...

    def claim(self) -> ResourceClaim:
        """Declare resource requirements.

        Called by coordinator to determine:
        - Which joints this task wants to control
        - Priority for conflict resolution
        - Control mode (position/velocity/effort)

        Returns:
            ResourceClaim with joints (frozenset) and priority (int)

        Note:
            The claim can change dynamically - coordinator calls this
            every tick for active tasks.
        """
        ...

    def is_active(self) -> bool:
        """Check if task should run this tick.

        Inactive tasks:
        - Skip compute() call
        - Don't participate in arbitration
        - Don't consume resources

        Returns:
            True if task should execute this tick
        """
        ...

    def compute(
        self, state: CoordinatorState
    ) -> JointCommandOutput | list[JointCommandOutput] | None:
        """Compute output command(s) given current state.

        Called by coordinator for active tasks each tick.

        CRITICAL: Use state.t_now for timing, NEVER time.time()!
        This ensures deterministic behavior and enables simulation.

        Args:
            state: CoordinatorState containing:
                   - joints: JointStateSnapshot with all joint states
                   - t_now: Current tick time (use this for all timing!)
                   - dt: Time since last tick

        Returns:
            One JointCommandOutput, a list of outputs for distinct joint groups
            using different modes, or None to send no command this tick.
            Every output shares this task's claim priority; arbitration uses
            each output's mode, not ResourceClaim.mode.
        """
        ...

    def on_preempted(self, by_task: str, joints: frozenset[JointName]) -> None:
        """Called ONCE per tick with ALL preempted joints aggregated.

        Called when a higher-priority task takes control of some of this
        task's joints. Allows task to gracefully handle being overridden.

        This is called ONCE per tick with ALL preempted joints, not once
        per joint. This reduces noise and improves performance.

        Args:
            by_task: Name of the preempting task (or "arbitration" if multiple)
            joints: All joints that were preempted this tick
        """
        ...

    def on_buttons(self, msg: Buttons) -> bool:
        """Handle button state from teleop controllers."""
        ...

    def on_cartesian_command(self, pose: Pose | PoseStamped, t_now: float) -> bool:
        """Handle incoming cartesian command (target or delta pose)."""
        ...

    def on_ee_twist_command(self, twist: TwistStamped, t_now: float) -> bool:
        """Handle routed spatial end-effector twist command."""
        ...

    def set_target_by_name(self, positions: dict[str, float], t_now: float) -> bool:
        """Handle servo position commands by joint name."""
        ...

    def set_velocities_by_name(self, velocities: dict[str, float], t_now: float) -> bool:
        """Handle velocity commands by joint name."""
        ...

    def reset_runtime_state(self, reactivate: bool | None = None) -> bool:
        """Clear transient state after a runtime discontinuity.

        Called on simulation/runtime discontinuities such as a MuJoCo
        respawn, where task histories and latched commands must be cleared
        without tearing down the coordinator. ``reactivate`` optionally
        re-engages a task that had stopped itself. Returns True if the task
        had state to reset.
        """
        ...

    def set_estop(self, estopped: bool) -> None:
        """Stop the task on an emergency stop, or let it run again when cleared.

        The coordinator sends robots nothing while stopped, so a task only
        needs to drop what it should not resume on clear, e.g. a half-done
        trajectory.
        """
        ...

    def measured_frame_poses(self, state: CoordinatorState) -> dict[str, PoseStamped]:
        """World poses of the frames this task controls, from this tick's measured joints.

        Forward kinematics on measured feedback, never the commanded target: a
        blocked or mid-motion arm reports where it actually is. Empty for tasks
        without a robot model.
        """
        ...


class BaseControlTask(ControlTask):
    """Base class with no-op defaults for optional listener methods.

    Inherit from this to avoid implementing empty methods
    in tasks that don't need them. Only override what your task uses.
    """

    _task_clock: Clock | None = None

    def bind_clock(self, clock: Clock) -> None:
        """Share the coordinator's publication clock with a registered task."""
        self._task_clock = clock

    def timestamp(self, t_now: float | None = None) -> float | None:
        """Use message defaults for standalone tasks and wall stamps for hardware."""
        if self._task_clock is None:
            return None
        if self._task_clock.simulated and t_now is not None:
            return t_now
        return self._task_clock.time()

    _name: str

    @property
    def name(self) -> str:
        """Unique task identifier, backed by ``self._name``."""
        return self._name

    def on_buttons(self, msg: Buttons) -> bool:
        """No-op default."""
        return False

    def on_cartesian_command(self, pose: Pose | PoseStamped, t_now: float) -> bool:
        """No-op default."""
        return False

    def on_ee_twist_command(self, twist: TwistStamped, t_now: float) -> bool:
        """No-op default."""
        return False

    def set_target_by_name(self, positions: dict[str, float], t_now: float) -> bool:
        """No-op default."""
        return False

    def set_velocities_by_name(self, velocities: dict[str, float], t_now: float) -> bool:
        """No-op default."""
        return False

    def reset_runtime_state(self, reactivate: bool | None = None) -> bool:
        """No-op default."""
        return False

    def set_estop(self, estopped: bool) -> None:
        """No-op default: the task resumes as it was when the stop is cleared."""

    def measured_frame_poses(self, state: CoordinatorState) -> dict[str, PoseStamped]:
        """No-op default."""
        return {}
