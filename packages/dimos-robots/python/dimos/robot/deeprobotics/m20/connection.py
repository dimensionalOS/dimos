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

"""Guarded high-level velocity connection for the Deep Robotics Lynx M20."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
import math
from threading import Condition, Event, RLock, Thread
import time
from typing import Any, Literal, TypeVar

from pydantic import Field
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.raw.sensor_msgs.BatteryState import BatteryState as LCMBatteryState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.msgs.std_msgs.UInt32 import UInt32
from dimos.navigation.spec import cancel_goal
from dimos.robot.deeprobotics.m20.basic_server import BasicServerLink, BatteryReport
from dimos.robot.deeprobotics.m20.constants import (
    CHARGE_CHARGING,
    CHARGE_COMMAND_START,
    CHARGE_COMMAND_STOP,
    CHARGE_ENTERING,
    CHARGE_ERROR,
    CHARGE_ERROR_NAMES,
    CHARGE_EXITING,
    CHARGE_IDLE,
    CHARGE_ON_DOCK,
    GAIT_BASIC,
    GAIT_FLAT_AGILE,
    GAIT_STAIR_AGILE,
    MOTION_RL_CONTROL,
    MOTION_SIT,
    MOTION_STAND,
    USAGE_MODE_NAVIGATION,
    WORLD_FRAME,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

T = TypeVar("T")

NavigationTerrain = Literal["flat", "stairs"]
_NAVIGATION_GAITS: dict[NavigationTerrain, int] = {
    "flat": GAIT_FLAT_AGILE,
    "stairs": GAIT_STAIR_AGILE,
}

_CHARGE_LABELS = {
    CHARGE_IDLE: "idle",
    CHARGE_ENTERING: "entering the dock",
    CHARGE_CHARGING: "charging",
    CHARGE_EXITING: "exiting the dock",
    CHARGE_ERROR: "error",
    CHARGE_ON_DOCK: "on the dock, not charging",
}
_CHARGE_BUSY_STATES = frozenset({CHARGE_ENTERING, CHARGE_CHARGING, CHARGE_EXITING, CHARGE_ON_DOCK})

ChargeTask = Literal["dock", "undock"]


@dataclass
class _ChargeJob:
    task: ChargeTask
    started: bool = False
    failure: str | None = None
    done: Event = field(default_factory=Event)


class _StoppingError(Exception):
    """The module started stopping during a standup or gait switch."""


class MonotonicClock:
    """The module's time source, and its waits and wakeups on its state condition."""

    def now(self) -> float:
        return time.monotonic()

    def wait(self, condition: Condition, timeout: float) -> None:
        condition.wait(timeout=timeout)

    def notify_all(self, condition: Condition) -> None:
        condition.notify_all()


class M20ConnectionConfig(ModuleConfig):
    """State-transition and basic-server settings for M20 control."""

    # how long a stand may take before standup gives up; raise it if a stand is slow on this robot
    stand_timeout_s: float = Field(default=12.0, gt=0.0)
    # how long to wait for walking control after a stand; raise it if the switch is slow
    rl_control_timeout_s: float = Field(default=5.0, gt=0.0)
    # how long to wait for the robot to confirm a gait change; raise it on a lossy network
    gait_timeout_s: float = Field(default=5.0, gt=0.0)
    # After a stand basic_server took two of its gait waits to settle.
    navigation_mode_attempts: int = Field(default=3, ge=1)
    # Raise if the robot drops gait commands more often than once per switch (e.g. after a firmware change).
    gait_command_attempts: int = Field(default=2, ge=1)
    # how long standup waits for the bridge to report that commands reach the robot
    control_ready_timeout_s: float = Field(default=15.0, gt=0.0)
    basic_server_host: str = "10.21.31.103"
    basic_server_tcp_port: int = Field(default=30001, ge=1, le=65535)
    basic_server_udp_port: int = Field(default=30000, ge=1, le=65535)
    # how long a basic_server request or shutdown join may take; raise it on a lossy network
    basic_server_timeout_s: float = Field(default=3.0, gt=0.0)
    # how long stop() waits for the robot to sit (0 doesn't wait)
    sit_timeout_s: float = Field(default=3.0, ge=0.0)
    auto_stand: bool = False
    # the pause after dock() is called, in which an undock can still cancel it before the robot moves
    dock_settle_s: float = Field(default=1.0, ge=0.0)
    # how long the robot may stay idle after the dock command before it counts as refused
    dock_start_timeout_s: float = Field(default=5.0, gt=0.0)
    # how long docking may take before it fails; raise it for a far or hard-to-reach dock
    dock_timeout_s: float = Field(default=60.0, gt=0.0)
    # how long reports may stop during docking before it fails
    dock_report_gap_s: float = Field(default=15.0, gt=0.0)
    # how long undocking may take before it fails
    undock_timeout_s: float = Field(default=45.0, gt=0.0)
    # basic_server's own gait-change wait (its waitForGaitChange timeout); match it if a firmware changes it.
    vendor_gait_wait_s: float = Field(default=3.0, gt=0.0)
    # A command_ready older than this counts as not ready (the bridge resends it at 10 Hz and may drop one); raise it on a lossy network.
    command_ready_max_age_s: float = Field(default=0.5, gt=0.0)
    # A basic_server report older than this counts as unknown; raise it on a lossy network.
    report_max_age_s: float = Field(default=3.0, gt=0.0)
    # How long auto_stand waits for a charge status before standing without one; raise it for a slow boot.
    charge_status_wait_s: float = Field(default=5.0, ge=0.0)
    # How long set_lights waits for a report showing the new flashlight state; raise it on a lossy network.
    light_confirm_s: float = Field(default=2.0, gt=0.0)
    # Pause before re-reading reports after a socket error; raise it if a broken network floods the log.
    basic_server_read_retry_s: float = Field(default=0.25, gt=0.0)


def dock_failure(
    status: int,
    entered: bool,
    elapsed_s: float,
    *,
    start_timeout_s: float,
    dock_timeout_s: float,
) -> str | None:
    """Return why docking failed, or None while it has not."""
    if status == CHARGE_CHARGING:
        return None
    if status == CHARGE_ERROR:
        return "the robot reported a charging error"
    if status == CHARGE_EXITING:
        return "the robot gave up and is backing off the dock"
    if status == CHARGE_IDLE:
        if entered:
            return "the robot stopped docking and returned to idle"
        if elapsed_s >= start_timeout_s:
            return "the robot did not accept the dock command"
        return None
    if elapsed_s >= dock_timeout_s:
        if status == CHARGE_ON_DOCK:
            return "the robot is on the dock but not charging"
        return f"timed out after {dock_timeout_s:g} s"
    return None


# basic_server Charge state -> BatteryState power_supply_status; any other state is off the dock.
_POWER_SUPPLY_STATUS: dict[int | None, int] = {
    None: LCMBatteryState.POWER_SUPPLY_STATUS_UNKNOWN,
    CHARGE_CHARGING: LCMBatteryState.POWER_SUPPLY_STATUS_CHARGING,
    CHARGE_ON_DOCK: LCMBatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING,
}


def _battery_state(report: BatteryReport, charge_status: int | None) -> BatteryState | None:
    """Combine the two packs into one BatteryState. A pack at 0 V is absent, not empty."""
    packs = [pack for pack in (report.left, report.right) if pack.voltage > 0.0]
    if not packs:
        return None
    return BatteryState(
        voltage=sum(pack.voltage for pack in packs) / len(packs),
        percentage=sum(pack.level for pack in packs) / len(packs) / 100.0,
        temperature=max(pack.temperature for pack in packs),
        power_supply_status=_POWER_SUPPLY_STATUS.get(
            charge_status, LCMBatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        ),
    )


class M20Connection(Module):
    """Expose the planner-facing M20 command and terrain surface.

    The hardware bridge owns ROS 2/DrDDS and the command watchdog. This module
    forwards ``requested_cmd_vel`` and its own movement RPCs on the standard DimOS
    ``cmd_vel`` stream, and drops them while docking or on the dock. The
    robot-local bridge consumes that stream and is the single command-validation
    and velocity-clamping boundary.

    ``standup()`` is the normal one-call operator entry point: it completes the
    vendor state and gait transitions and waits for the command path.
    ``set_navigation_terrain()`` is the only exposed vendor-specific control and
    selects one of the documented agile navigation gaits without exposing raw
    gait values.
    """

    config: M20ConnectionConfig

    cmd_vel: Out[Twist]
    requested_cmd_vel: In[Twist]
    command_ready: In[Bool]
    motion_state: In[Int32]
    gait_state: In[UInt32]
    odometry: In[Odometry]
    motion_state_cmd: Out[Int32]
    gait_cmd: Out[UInt32]
    odom: Out[PoseStamped]
    goal: Out[PoseStamped]
    battery: Out[BatteryState]

    def __init__(self, *, clock: MonotonicClock | None = None, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # every deadline, report age and state wait goes through this clock, replaceable so tests can drive time
        self._clock = clock or MonotonicClock()
        self._lock = RLock()
        self._state_condition = Condition(self._lock)
        self._command_ready = False
        self._command_ready_at = -math.inf
        self._motion_state: int | None = None
        self._gait_state: int | None = None
        self._navigation_terrain: NavigationTerrain = "stairs"
        self._stopping = Event()
        self._auto_stand_thread: Thread | None = None
        self._basic_server = BasicServerLink(
            host=self.config.basic_server_host,
            tcp_port=self.config.basic_server_tcp_port,
            udp_port=self.config.basic_server_udp_port,
            timeout_s=self.config.basic_server_timeout_s,
            read_retry_s=self.config.basic_server_read_retry_s,
            on_report=self._on_basic_server_report,
            on_battery=self._on_battery_report,
            clock=self._clock.now,
        )
        self._charge_job: _ChargeJob | None = None
        self._charge_thread: Thread | None = None
        # True once the goal was cancelled in the current docking/on-dock period.
        self._busy_goal_cancelled = False
        # True once velocity was dropped after that cancel, so a later goal may still be active
        self._dropped_since_cancel = False
        # counts every basic_server report, so a watcher can tell one landed while it was busy
        self._reports_seen = 0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(self.requested_cmd_vel.subscribe(self._on_requested_cmd_vel))
        )
        self.register_disposable(Disposable(self.command_ready.subscribe(self._on_command_ready)))
        self.register_disposable(Disposable(self.motion_state.subscribe(self._on_motion_state)))
        self.register_disposable(Disposable(self.gait_state.subscribe(self._on_gait_state)))
        self.register_disposable(
            Disposable(
                self.odometry.subscribe(
                    lambda odometry: self.odom.publish(odometry.to_pose_stamped())
                )
            )
        )
        self._stopping.clear()
        self._basic_server.start()
        if self.config.auto_stand:
            self._auto_stand_thread = Thread(
                target=self._auto_stand, name="m20-auto-stand", daemon=True
            )
            self._auto_stand_thread.start()

    def _auto_stand(self) -> None:
        if not self._wait_for_charge_status(self.config.charge_status_wait_s):
            if self._stopping.is_set():
                return
            logger.warning(
                "M20 reported no charge status, so it stands up without knowing it is off the dock"
            )
        if self._charge_busy():
            logger.info("M20 is on the dock, so it will leave before standing up")
            try:
                self.undock()
            except RuntimeError as error:
                if not self._stopping.is_set():
                    logger.error("M20 did not leave the dock on start: %s", error)
        elif not self.standup() and not self._stopping.is_set():
            logger.error("M20 did not stand up on start")

    @rpc
    def stop(self) -> None:
        with self._state_condition:
            self._stopping.set()
            self._clock.notify_all(self._state_condition)
        if self._charge_busy():
            logger.warning("M20 is on the dock, so it will stay as it is")
        elif self.config.auto_stand:
            self.liedown()
            sat = self._wait_for(
                lambda: self._motion_state == MOTION_SIT, self.config.sit_timeout_s
            )
            if not sat:
                logger.warning("M20 did not confirm Sit before stopping")
        else:
            self.stop_movement()
        for thread in (self._charge_thread, self._auto_stand_thread):
            if thread is not None:
                thread.join(timeout=self.config.basic_server_timeout_s)
        self._basic_server.stop()
        super().stop()

    @rpc
    def move(self, twist: Twist, duration: float = 0.0) -> bool:
        """Publish velocity to the native validation boundary.

        ``duration`` is accepted for connection compatibility. Command lifetime
        is enforced by the native bridge's monotonic watchdog.
        """
        del duration
        if self._refuse_while_charging("move"):
            return False
        # checked and published under the lock, so nothing lands after stop()'s zero
        with self._lock:
            if self._stopping.is_set():
                return False
            ready = self._ready_to_move()
            self.cmd_vel.publish(twist)
        return ready

    @rpc
    def stop_movement(self) -> None:
        """Publish an immediate zero velocity without disabling future commands.

        Velocity would fight the vendor's own docking, so a dock in progress is
        cancelled instead.
        """
        with self._lock:
            job = self._charge_job
            docking = (job is not None and job.task == "dock") or (
                self._fresh_charge_status() == CHARGE_ENTERING
            )
        if docking:
            logger.info("M20 stop_movement cancels docking")
            try:
                self._start_undock()
            except RuntimeError as error:
                logger.warning("M20 stop_movement did not cancel docking: %s", error)
        elif self._charge_busy():
            logger.info("M20 stop_movement left the robot to the vendor's dock control")
        else:
            self.cmd_vel.publish(Twist.zero())

    @rpc
    def standup(self) -> bool:
        """Bring the M20 to a command-enabled, navigation-ready standing state."""
        if self._refuse_while_charging("standup"):
            return False
        try:
            return self._stand()
        except _StoppingError:
            logger.info("M20 standup cancelled because the module is stopping")
            return False

    def _stand(self) -> bool:
        with self._lock:
            was_walking = self._motion_state == MOTION_RL_CONTROL
        if not self._ensure_rl_control():
            return False
        attempts = self.config.navigation_mode_attempts
        with self._lock:
            terrain = self._navigation_terrain
        gait = _NAVIGATION_GAITS[terrain]
        gait_wait_s = self.config.vendor_gait_wait_s

        def navigating() -> bool:
            # no report yet counts as navigating
            return self._basic_server.usage_mode in (None, USAGE_MODE_NAVIGATION)

        if not was_walking:
            # A stand makes basic_server reset the mode and gait, losing any mode sent before.
            self._wait_unless_stopping(
                lambda: self._gait_state == GAIT_BASIC, gait_wait_s * attempts
            )

        # Right after a stand basic_server answers OK to a usage mode but drops it, so resend on a fallback.
        for attempt in range(1, attempts + 1):
            if not self._basic_server.set_usage_mode(USAGE_MODE_NAVIGATION):
                logger.error("M20 basic_server rejected the navigation usage mode")
                return False
            # A report from before the switch can still show the old mode.
            self._wait_unless_stopping(navigating, gait_wait_s)
            # Switching usage mode resets the gait to Basic: confirm that, then select the navigation gait.
            if not self._set_gait_and_wait(GAIT_BASIC):
                logger.error("M20 did not confirm the Basic gait")
                return False
            if not self._set_gait_and_wait(gait):
                logger.error("M20 did not confirm the agile %s navigation gait", terrain)
                return False
            if self._holds(
                lambda: self._gait_state == gait and navigating(),
                gait_wait_s,
            ):
                break
            if attempt == attempts:
                logger.error(
                    "M20 dropped navigation mode %d times right after accepting it", attempts
                )
                return False
            logger.warning("M20 dropped navigation mode, sending it again")
        if not self._wait_unless_stopping(self._ready_to_move, self.config.control_ready_timeout_s):
            logger.error("M20 robot control path did not become ready")
            return False
        return True

    @rpc
    def liedown(self) -> bool:
        """Disable velocity output and command the M20 to its Sit/prone state."""
        if self._refuse_while_charging("liedown"):
            return False
        self.stop_movement()
        self.motion_state_cmd.publish(Int32(MOTION_SIT))
        return True

    @rpc
    def set_navigation_terrain(self, terrain: NavigationTerrain) -> bool:
        """Select the agile navigation gait for flat ground or stairs.

        Call this while the robot is stationary. In RL Control the switch is
        applied immediately and confirmed through ``/MOTION_INFO``. Otherwise
        the selection is retained and applied by the next ``standup()``.
        """
        if self._refuse_while_charging("set_navigation_terrain"):
            return False
        gait = _NAVIGATION_GAITS.get(terrain)
        if gait is None:
            logger.error("Unsupported M20 navigation terrain: %s", terrain)
            return False

        with self._lock:
            if self._motion_state != MOTION_RL_CONTROL:
                self._navigation_terrain = terrain
                logger.info("M20 will select the agile %s gait on next standup", terrain)
                return True
            if self._gait_state == gait:
                self._navigation_terrain = terrain
                return True

        self.stop_movement()
        try:
            switched = self._set_gait_and_wait(gait)
        except _StoppingError:
            return False
        if switched:
            with self._lock:
                self._navigation_terrain = terrain
            logger.info("M20 selected the agile %s navigation gait", terrain)
        else:
            logger.error("M20 did not confirm the agile %s navigation gait", terrain)

        return switched

    @rpc
    def dock(self) -> None:
        """Dock and charge. Returns once charging. Raises RuntimeError with the reason otherwise.

        The robot must stand still about 2 m in front of the dock, facing both reflectors.
        """
        self._finish(self._start_dock())

    @rpc
    def undock(self) -> None:
        """Leave the dock and stand ready to navigate. Raises RuntimeError on failure.

        Returns at once when the robot is off the dock.
        """
        job = self._start_undock()
        if job is not None:
            self._finish(job)

    @rpc
    def charge_status(self) -> str:
        """Report the robot's charging state, its battery level and any charging error."""
        status = self._fresh_charge_status()
        fault = self._basic_server.charge_fault
        parts = ["unknown" if status is None else _CHARGE_LABELS.get(status, "unknown")]
        battery = self._fresh_battery_state()
        if battery is not None:
            parts.append(f"battery {battery.percentage:.0%}")
        if fault is not None:
            parts.append(f"error {_charge_error_text(fault.code)}")
        return ", ".join(parts)

    @rpc
    def set_lights(self, front: bool, back: bool) -> bool:
        """Switch the front and back flashlights. Returns True once the robot reports the new state."""
        requested_at = self._clock.now()
        if not self._basic_server.set_lights(front, back):
            return False

        def switched() -> bool:
            report = self._basic_server.lights
            return (
                report is not None
                and report.received_at > requested_at
                and (report.front, report.back) == (front, back)
            )

        try:
            confirmed = self._wait_unless_stopping(switched, self.config.light_confirm_s)
        except _StoppingError:
            return False
        if not confirmed:
            logger.error("M20 did not report the flashlights switched")
        return confirmed

    @staticmethod
    def _finish(job: _ChargeJob) -> None:
        job.done.wait()
        if job.failure is not None:
            raise RuntimeError(job.failure)

    def _start_dock(self) -> _ChargeJob:
        with self._state_condition:
            if self._charge_job is not None and self._charge_job.task == "dock":
                raise RuntimeError("Not docking: a dock is already under way.")
            refusal = self._dock_refusal()
            if refusal is not None:
                raise RuntimeError(f"Not docking: {refusal}.")
            job = _ChargeJob("dock")
            self._charge_job = job
            self._basic_server.charge_fault = None

        try:
            self.goal.publish(cancel_goal(frame_id=WORLD_FRAME))
        except Exception:
            with self._state_condition:
                if self._charge_job is job:
                    self._charge_job = None
            raise
        self._charge_thread = Thread(
            target=self._run_dock, args=(job,), name="m20-dock", daemon=True
        )
        self._charge_thread.start()
        return job

    def _start_undock(self) -> _ChargeJob | None:
        """Start leaving the dock. Returns None when there is nothing to wait for."""
        with self._state_condition:
            current = self._charge_job
            if current is not None and current.task == "undock":
                raise RuntimeError("Not undocking: an undock is already under way.")
            if current is not None and not current.started:
                self._charge_job = None
                self._clock.notify_all(self._state_condition)
                return None
            status = self._fresh_charge_status()
            if current is None and status == CHARGE_IDLE:
                return None
            previous = self._charge_thread
            job = _ChargeJob("undock")
            self._charge_job = job
            self._clock.notify_all(self._state_condition)

        commanded_at = self._clock.now()
        if status != CHARGE_EXITING and not self._basic_server.send_charge(CHARGE_COMMAND_STOP):
            with self._state_condition:
                self._charge_job = None
            raise RuntimeError("Not undocking: could not reach the robot.")
        self._charge_thread = Thread(
            target=self._run_undock,
            args=(job, previous, commanded_at),
            name="m20-undock",
            daemon=True,
        )
        self._charge_thread.start()
        return job

    def _dock_refusal(self) -> str | None:
        status = self._fresh_charge_status()
        if status is None:
            return "the robot is not reporting its charge status"
        if self._charge_job is not None:
            return "an undock is still running"
        if self._charge_thread is not None and self._charge_thread.is_alive():
            return "the last dock or undock is still finishing"
        if status != CHARGE_IDLE:
            return f"its charge status is {_CHARGE_LABELS.get(status, status)}"
        if self._motion_state != MOTION_RL_CONTROL:
            return "the robot is not standing ready to walk"
        return None

    def _run_dock(self, job: _ChargeJob) -> None:
        try:
            job.failure = self._watch_dock(job)
        except _StoppingError:
            job.failure = "Stopped docking, module stopping."
        except Exception:
            logger.exception("M20 dock failed")
            job.failure = "Docking failed with an internal error."
        logger.info("M20 dock: %s", job.failure or "Docked and charging.")
        self._end_charge_job(job)

    def _watch_dock(self, job: _ChargeJob) -> str | None:
        """Wait for the robot to charge and return why it did not, or None."""
        with self._state_condition:
            self._wait_for(
                lambda: self._charge_job is not job or self._stopping.is_set(),
                self.config.dock_settle_s,
            )
            if self._charge_job is not job:
                return "Docking cancelled before it started."
            if self._stopping.is_set():
                return "Docking cancelled, module stopping."
            job.started = True
            if not self._basic_server.send_charge(CHARGE_COMMAND_START):
                return "Docking failed: could not reach the robot."

        started_at = self._clock.now()
        entered = False
        reported: int | None = None
        # The robot can clear its error as it gives up, so keep the last one seen for the verdict.
        error: int | None = None
        silent_since: float | None = None
        seen = self._reports_seen
        first = True
        while True:
            with self._state_condition:
                if not first and self._charge_job is job and not self._stopping.is_set():
                    # Reports, undock and stop notify; the deadlines catch reports going quiet.
                    report = self._basic_server.charge
                    if silent_since is not None:
                        # while silent only the report gap can end the wait
                        deadlines = [silent_since + self.config.dock_report_gap_s]
                    else:
                        # before entering only the start timeout can fail it, after only the overall one
                        timeout_s = (
                            self.config.dock_timeout_s
                            if entered
                            else self.config.dock_start_timeout_s
                        )
                        deadlines = [started_at + timeout_s]
                        if report is not None:
                            deadlines.append(report.received_at + self.config.report_max_age_s)

                    def changed(seen: int = seen) -> bool:
                        # a report that landed while the last one was judged ends the wait at once
                        return (
                            self._reports_seen != seen
                            or self._charge_job is not job
                            or self._stopping.is_set()
                        )

                    self._wait_for(changed, self._seconds_until(*deadlines))
                first = False
                if self._charge_job is not job:
                    return "Docking cancelled by undock."
                if self._stopping.is_set():
                    return "Stopped watching docking, module stopping."
                seen = self._reports_seen
                status = self._fresh_charge_status()
                fault = self._basic_server.charge_fault
                error = fault.code if fault is not None else error

            if status is None:
                now = self._clock.now()
                if silent_since is None:
                    silent_since = now
                if now - silent_since < self.config.dock_report_gap_s:
                    continue
                self._basic_server.send_charge(CHARGE_COMMAND_STOP)
                return (
                    "Docking failed: the robot stopped reporting its charge status. "
                    f"{self._resume_navigation(job)}"
                )
            silent_since = None
            entered = entered or status != CHARGE_IDLE
            if status != reported and status != CHARGE_IDLE:
                reported = status
                label = _CHARGE_LABELS.get(status, str(status))
                logger.info("M20 charge status: %s", label)

            if status == CHARGE_CHARGING:
                return None
            failure = dock_failure(
                status,
                entered,
                self._clock.now() - started_at,
                start_timeout_s=self.config.dock_start_timeout_s,
                dock_timeout_s=self.config.dock_timeout_s,
            )
            if failure is None:
                continue
            if status in (CHARGE_ENTERING, CHARGE_ON_DOCK):
                self._basic_server.send_charge(CHARGE_COMMAND_STOP)
            detail = "" if error is None else f" ({_charge_error_text(error)})"
            return f"Docking failed: {failure}{detail}. {self._resume_navigation(job)}"

    def _resume_navigation(self, job: _ChargeJob) -> str:
        """Restore navigation mode once the robot is idle, because idle switches it to Basic."""
        with self._state_condition:
            self._wait_for(
                lambda: (
                    self._charge_job is not job
                    or self._stopping.is_set()
                    or self._fresh_charge_status() == CHARGE_IDLE
                ),
                self.config.undock_timeout_s,
            )
            if self._charge_job is not job:
                return "Undocking took over."
            if self._stopping.is_set():
                return "The module is stopping."
            if self._fresh_charge_status() != CHARGE_IDLE:
                return "The robot did not return to idle, so navigation mode was not restored."
            if self._motion_state != MOTION_RL_CONTROL:
                return "The robot is not standing. Call standup() before navigating."
        if not self._stand():
            return "The robot did not return to navigation mode. Call standup() before navigating."
        return "The robot is standing ready to navigate."

    def _run_undock(self, job: _ChargeJob, previous: Thread | None, commanded_at: float) -> None:
        try:
            if previous is not None:
                previous.join()
            job.failure = self._watch_undock(commanded_at)
            if job.failure is None and not self._stand():
                job.failure = "Off the dock, but the robot did not stand ready to navigate."
        except _StoppingError:
            job.failure = "Stopped undocking, module stopping."
        except Exception:
            logger.exception("M20 undock failed")
            job.failure = "Undocking failed with an internal error."
        logger.info("M20 undock: %s", job.failure or "Off the dock and ready to navigate.")
        self._end_charge_job(job)

    def _end_charge_job(self, job: _ChargeJob) -> None:
        """Cancel a goal dropped during the job and open the velocity gate in one lock."""
        try:
            # under the lock, so no velocity can be dropped between the check and the gate opening
            with self._state_condition:
                if self._dropped_since_cancel:
                    self._cancel_late_goal()
                self._open_charge_gate(job)
        except Exception:
            logger.exception("M20 could not cancel the goal sent while docking")
            job.failure = job.failure or "Could not cancel the goal sent during the dock or undock."
            with self._state_condition:
                self._open_charge_gate(job)
        finally:
            job.done.set()

    def _open_charge_gate(self, job: _ChargeJob) -> None:
        if self._charge_job is job:
            self._charge_job = None
        self._rearm_goal_cancel()
        self._clock.notify_all(self._state_condition)

    def _watch_undock(self, commanded_at: float) -> str | None:
        """Wait for the robot to leave the dock and return why it did not, or None."""
        started_at = self._clock.now()
        idle_since: float | None = None
        with self._state_condition:
            while True:
                if self._stopping.is_set():
                    return "Stopped watching undocking, module stopping."
                report = self._basic_server.charge
                # Only a report received after the stop command shows the robot's answer to it.
                if report is not None and report.received_at > commanded_at:
                    # an error raised after the command, new or returning, not one left from before it
                    fault = self._basic_server.charge_fault
                    if fault is not None and fault.since > commanded_at:
                        return f"Undocking failed: {_charge_error_text(fault.code)}."
                    # status and freshness from this one report, so a newer one can't pass as the second
                    fresh = self._clock.now() - report.received_at <= self.config.report_max_age_s
                    if not fresh or report.status != CHARGE_IDLE:
                        idle_since = None
                    elif idle_since is None:
                        idle_since = report.received_at
                    # Idle in a second report, so the error list sent alongside the first has landed.
                    elif report.received_at > idle_since:
                        return None
                elapsed = self._clock.now() - started_at
                if elapsed >= self.config.undock_timeout_s:
                    return f"Undocking failed: not off the dock after {elapsed:.0f} s."
                # Reports and stop notify; the deadline is the undock timeout.
                self._clock.wait(
                    self._state_condition,
                    self._seconds_until(started_at + self.config.undock_timeout_s),
                )

    def _refuse_while_charging(self, action: str) -> bool:
        if not self._charge_busy():
            return False
        logger.warning("M20 refused %s while docking or on the dock", action)
        return True

    def _charge_busy(self) -> bool:
        report = self._basic_server.charge
        on_dock = report is not None and report.status in _CHARGE_BUSY_STATES
        with self._lock:
            return on_dock or self._charge_job is not None

    def _fresh_charge_status(self) -> int | None:
        report = self._basic_server.charge
        if report is None or self._clock.now() - report.received_at > self.config.report_max_age_s:
            return None
        return report.status

    def _fresh_battery_state(self) -> BatteryState | None:
        report = self._basic_server.battery
        if report is None or self._clock.now() - report.received_at > self.config.report_max_age_s:
            return None
        return _battery_state(report, self._fresh_charge_status())

    def _wait_for_charge_status(self, timeout_s: float) -> bool:
        with self._state_condition:
            self._wait_for(
                lambda: self._stopping.is_set() or self._fresh_charge_status() is not None,
                timeout_s,
            )
            return self._fresh_charge_status() is not None

    def _on_basic_server_report(self) -> None:
        with self._state_condition:
            self._reports_seen += 1
            late_goal = not self._charge_busy() and self._rearm_goal_cancel()
            self._clock.notify_all(self._state_condition)
        if late_goal:
            self._cancel_late_goal()

    def _on_battery_report(self, report: BatteryReport) -> None:
        state = _battery_state(report, self._fresh_charge_status())
        if state is not None:
            self.battery.publish(state)

    def _on_requested_cmd_vel(self, twist: Twist) -> None:
        # read before waiting on the lock, so velocity that arrives while a job ends stays dropped
        arrived_during_job = self._charge_job is not None
        if not self._charge_busy():
            if arrived_during_job:
                return
            with self._lock:
                late_goal = self._rearm_goal_cancel()
            if late_goal:
                self._cancel_late_goal()
            # checked and published under the lock, so nothing lands after stop()'s zero
            with self._lock:
                if not self._stopping.is_set():
                    self.cmd_vel.publish(twist)
            return
        # Cancel once per busy period; a report or velocity seen while not busy rearms it.
        with self._lock:
            cancel = not self._busy_goal_cancelled
            self._busy_goal_cancelled = True
            self._dropped_since_cancel = not cancel
        if cancel:
            logger.warning("M20 dropped velocity while docking or on the dock, cancelling the goal")
            self.goal.publish(cancel_goal(frame_id=WORLD_FRAME))

    def _rearm_goal_cancel(self) -> bool:
        """End the busy period; returns True when velocity was dropped after its cancel."""
        late_goal = self._dropped_since_cancel
        self._busy_goal_cancelled = False
        self._dropped_since_cancel = False
        return late_goal

    def _cancel_late_goal(self) -> None:
        logger.warning("M20 dropped velocity for a goal sent while docking, cancelling it")
        self.goal.publish(cancel_goal(frame_id=WORLD_FRAME))

    def _on_command_ready(self, msg: Bool) -> None:
        with self._state_condition:
            self._command_ready = bool(msg.data)
            self._command_ready_at = self._clock.now()
            self._clock.notify_all(self._state_condition)

    def _ready_to_move(self) -> bool:
        # a recent True only: the bridge drops command_ready under congestion, so a lost False must not leave a stale True
        return (
            self._command_ready
            and self._clock.now() - self._command_ready_at <= self.config.command_ready_max_age_s
        )

    def _on_motion_state(self, msg: Int32) -> None:
        with self._state_condition:
            self._motion_state = int(msg.data)
            self._clock.notify_all(self._state_condition)

    def _on_gait_state(self, msg: UInt32) -> None:
        with self._state_condition:
            self._gait_state = int(msg.data)
            self._clock.notify_all(self._state_condition)

    def _ensure_rl_control(self) -> bool:
        with self._lock:
            motion_state = self._motion_state
        if motion_state == MOTION_RL_CONTROL:
            return True
        if motion_state != MOTION_STAND:
            self._command(self.motion_state_cmd, Int32(MOTION_STAND))
            if not self._wait_unless_stopping(
                lambda: self._motion_state == MOTION_STAND, self.config.stand_timeout_s
            ):
                logger.error("M20 did not confirm Stand before the transition timeout")
                return False
        self._command(self.motion_state_cmd, Int32(MOTION_RL_CONTROL))
        if not self._wait_unless_stopping(
            lambda: self._motion_state == MOTION_RL_CONTROL, self.config.rl_control_timeout_s
        ):
            logger.error("M20 did not confirm RL Control after standing")
            return False
        return True

    def _set_gait_and_wait(self, gait: int) -> bool:
        # The robot drops a gait command that arrives with its own reset to Basic.
        for _attempt in range(self.config.gait_command_attempts):
            self._command(self.gait_cmd, UInt32(gait))
            if self._wait_unless_stopping(
                lambda: self._gait_state == gait, self.config.gait_timeout_s
            ):
                return True
        return False

    def _command(self, stream: Out[T], msg: T) -> None:
        with self._lock:
            if self._stopping.is_set():
                raise _StoppingError
            stream.publish(msg)

    def _holds(self, condition: Callable[[], bool], duration_s: float) -> bool:
        """Watch for duration_s and return False as soon as condition stops holding."""
        with self._state_condition:
            self._wait_for(lambda: self._stopping.is_set() or not condition(), duration_s)
            if self._stopping.is_set():
                raise _StoppingError
            return condition()

    def _wait_unless_stopping(self, ready: Callable[[], bool], timeout_s: float) -> bool:
        with self._state_condition:
            self._wait_for(lambda: self._stopping.is_set() or ready(), timeout_s)
            if self._stopping.is_set():
                raise _StoppingError
            return ready()

    def _wait_for(self, ready: Callable[[], bool], timeout_s: float) -> bool:
        """Condition.wait_for on the state condition, timed by the module's clock."""
        with self._state_condition:
            deadline = self._clock.now() + timeout_s
            while not ready():
                remaining = deadline - self._clock.now()
                if remaining <= 0:
                    return False
                self._clock.wait(self._state_condition, remaining)
            return True

    def _seconds_until(self, *deadlines: float) -> float:
        """Seconds until the earliest deadline on the module's clock, 0 once one is due."""
        return max(0.0, min(deadlines) - self._clock.now())


def _charge_error_text(code: int) -> str:
    return f"{code:#x} {CHARGE_ERROR_NAMES.get(code, 'unknown')}"
