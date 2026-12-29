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

"""Streaming joint velocity task for real-time velocity control.

Accepts streaming joint velocities (e.g., from joystick) and outputs them
directly to hardware each tick. Useful for joystick control, force feedback,
or any velocity-mode real-time control.

SAFETY: On timeout, sends zero velocities to stop motion (configurable).
"""

from __future__ import annotations

from dataclasses import dataclass
import threading
import time
from typing import TYPE_CHECKING, Any

from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.protocol.service.spec import BaseConfig
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.msgs.sensor_msgs.JointState import JointState

logger = setup_logger()


@dataclass
class JointVelocityTaskConfig:
    """Configuration for velocity task.

    Attributes:
        joint_names: List of joint names this task controls
        priority: Priority for arbitration (higher wins)
        timeout: If no command received for this many seconds, trigger timeout behavior
        zero_on_timeout: If True, send zero velocities on timeout (safety). If False, go inactive.
        live_input: Use a host watchdog for operator input. Set False for a simulated producer.
    """

    joint_names: list[str]
    priority: int = 10
    timeout: float = 0.2  # 200ms default - shorter for safety
    zero_on_timeout: bool = True  # Send zeros to stop motion
    live_input: bool = True


class JointVelocityTask(BaseControlTask):
    """Streaming joint velocity control for joystick/force feedback.

    Accepts target velocities via set_velocities() or set_velocities_by_name()
    and outputs them each tick. Uses VELOCITY mode for direct velocity control.

    SAFETY: On timeout (no update for timeout seconds):
    - If zero_on_timeout=True: sends zero velocities to stop motion
    - If zero_on_timeout=False: goes inactive (hardware may coast)

    Example:
        >>> task = JointVelocityTask(
        ...     name="velocity_arm",
        ...     config=JointVelocityTaskConfig(
        ...         joint_names=["arm/joint1", "arm/joint2", "arm/joint3"],
        ...         priority=10,
        ...         timeout=0.2,
        ...         zero_on_timeout=True,
        ...     ),
        ... )
        >>> coordinator.add_task(task)
        >>> task.start()
        >>>
        >>> # From joystick callback:
        >>> task.set_velocities([0.1, -0.05, 0.0], t_now=time.perf_counter())
    """

    def __init__(self, name: str, config: JointVelocityTaskConfig) -> None:
        """Initialize velocity task.

        Args:
            name: Unique task name
            config: Task configuration
        """
        if not config.joint_names:
            raise ValueError(f"JointVelocityTask '{name}' requires at least one joint")

        self._name = name
        self._config = config
        self._joint_names = frozenset(config.joint_names)
        self._joint_names_list = list(config.joint_names)
        self._num_joints = len(config.joint_names)

        # Current velocities (thread-safe)
        self._lock = threading.RLock()
        self._velocities: list[float] | None = None
        self._last_update_time: float = 0.0
        self._active = False
        self._estopped = False
        self._timed_out = False  # Track timeout state for logging

        logger.info(f"JointVelocityTask {name} initialized for joints: {config.joint_names}")

    def claim(self) -> ResourceClaim:
        """Declare resource requirements."""
        return ResourceClaim(
            joints=self._joint_names,
            priority=self._config.priority,
            mode=ControlMode.VELOCITY,
        )

    def is_active(self) -> bool:
        """Check if task should run this tick."""
        with self._lock:
            # Active if started, even if timed out (we still send zeros)
            if self._config.zero_on_timeout:
                return self._active
            else:
                return self._active and self._velocities is not None

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        """Output current target velocities.

        Args:
            state: Current coordinator state

        Returns:
            JointCommandOutput with velocities, or None if inactive
        """
        with self._lock:
            if self._estopped or not self._active:
                return None

            # Check timeout
            if self._config.timeout > 0 and self._velocities is not None:
                time_since_update = self._watchdog_time(state.t_now) - self._last_update_time
                if time_since_update > self._config.timeout:
                    if not self._timed_out:
                        # Teleop sends a zero command on release, then stays silent.
                        # Only stale motion commands indicate an unexpected timeout.
                        if any(self._velocities):
                            logger.warning(
                                f"JointVelocityTask {self._name} timed out "
                                f"(no update for {time_since_update:.3f}s)"
                            )
                        self._timed_out = True

                    if self._config.zero_on_timeout:
                        # SAFETY: Send zeros to stop motion
                        return JointCommandOutput(
                            joint_names=self._joint_names_list,
                            velocities=[0.0] * self._num_joints,
                            mode=ControlMode.VELOCITY,
                        )
                    else:
                        # Go inactive
                        self._active = False
                        return None

            if self._velocities is None:
                return None

            # Reset timeout flag on successful output
            self._timed_out = False

            return JointCommandOutput(
                joint_names=self._joint_names_list,
                velocities=list(self._velocities),
                mode=ControlMode.VELOCITY,
            )

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        """Handle preemption by higher-priority task.

        Args:
            by_task: Name of preempting task
            joints: Joints that were preempted
        """
        if joints & self._joint_names:
            logger.warning(
                f"JointVelocityTask {self._name} preempted by {by_task} on joints {joints}"
            )

    def _watchdog_time(self, t_now: float) -> float:
        # The operator can disconnect while the simulated robot is paused.
        if self._config.live_input and self._task_clock is not None and self._task_clock.simulated:
            return time.monotonic()
        return t_now

    def set_velocities(self, velocities: list[float], t_now: float) -> bool:
        """Set target joint velocities.

        Call this from your joystick callback or other data source.

        Args:
            velocities: Joint velocities in rad/s (must match joint_names length)
            t_now: Current time (from coordinator or time.perf_counter())

        Returns:
            True if accepted, False if wrong number of joints
        """
        if len(velocities) != self._num_joints:
            logger.warning(
                f"JointVelocityTask {self._name}: expected {self._num_joints} "
                f"velocities, got {len(velocities)}"
            )
            return False

        with self._lock:
            if self._estopped:
                return False
            self._velocities = list(velocities)
            self._last_update_time = self._watchdog_time(t_now)
            self._active = True
            self._timed_out = False

        return True

    def set_velocities_by_name(self, velocities: dict[str, float], t_now: float) -> bool:
        """Set target velocities by joint name.

        Extracts only the joints this task controls from the dict.
        Useful for routing when multiple tasks share an input stream.

        Args:
            velocities: {joint_name: velocity} dict (can contain extra joints)
            t_now: Current time

        Returns:
            True if all required joints found, False if any missing
        """
        ordered = []
        for name in self._joint_names_list:
            if name not in velocities:
                # Missing joint - don't update
                return False
            ordered.append(velocities[name])

        return self.set_velocities(ordered, t_now)

    def on_joint_command(self, msg: JointState, t_now: float) -> bool:
        """Uniform stream handler: digest the velocity half of a joint_command."""
        # Position-bearing messages belong to the servo half (the coordinator
        # routes position XOR velocity; positions win when both are present).
        if msg.position or not msg.velocity:
            return False
        return self.set_velocities_by_name(dict(zip(msg.name, msg.velocity, strict=True)), t_now)

    def set_estop(self, estopped: bool) -> None:
        """Invalidate cached commands; only fresh post-clear input may authorize motion."""
        with self._lock:
            if estopped or self._estopped:
                self._velocities = None
                self._active = False
                self._timed_out = False
            self._estopped = estopped

    def start(self) -> None:
        """Activate the task (start accepting and outputting commands)."""
        with self._lock:
            self._active = not self._estopped
            self._timed_out = False
        logger.info(f"JointVelocityTask {self._name} started")

    def stop(self) -> None:
        """Deactivate the task (stop outputting commands)."""
        with self._lock:
            self._active = False
        logger.info(f"JointVelocityTask {self._name} stopped")

    def clear(self) -> None:
        """Clear current velocities and deactivate."""
        with self._lock:
            self._velocities = None
            self._active = False
            self._timed_out = False
        logger.info(f"JointVelocityTask {self._name} cleared")

    def is_streaming(self) -> bool:
        """Check if actively receiving and outputting commands."""
        with self._lock:
            return self._active and self._velocities is not None and not self._timed_out


class JointVelocityTaskParams(BaseConfig):
    timeout: float = 0.2
    zero_on_timeout: bool = True
    live_input: bool = True


def create_task(cfg: Any) -> JointVelocityTask:
    params = JointVelocityTaskParams.model_validate(cfg.params)
    return JointVelocityTask(
        cfg.name,
        JointVelocityTaskConfig(
            joint_names=cfg.joint_names,
            priority=cfg.priority,
            timeout=params.timeout,
            zero_on_timeout=params.zero_on_timeout,
            live_input=params.live_input,
        ),
    )
