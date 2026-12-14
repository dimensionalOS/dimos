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

"""Tick loop for the ControlCoordinator.

This module contains the core control loop logic:
- Read state from every robot
- Compute outputs from all active tasks
- Arbitrate conflicts per-joint (highest priority wins)
- Send each robot its command
- Publish aggregated joint state

Separated from coordinator.py following the DimOS pattern of
splitting coordination logic from module wrapper.
"""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING, Literal, NamedTuple

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.task import (
    ControlMode,
    ControlTask,
    CoordinatorState,
    JointCommandOutput,
    JointStateSnapshot,
    MotorCommand,
    ResourceClaim,
    SensorStateSnapshot,
)
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable

    from dimos.control.components import HardwareId, JointName, TaskName
    from dimos.control.connection_source import ConnectionSource
    from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped

logger = setup_logger()

_POSITION_MODES = (ControlMode.POSITION, ControlMode.SERVO_POSITION)

#: ``wall``: tick ``tick_rate`` times a second. ``lockstep``: tick once per robot reading,
#: on the robot's clock, and command the robot only when a task has something to send.
TickClock = Literal["wall", "lockstep"]


class JointWinner(NamedTuple):
    """Tracks the winning task for a joint during arbitration."""

    priority: int
    value: float | MotorCommand  # MotorCommand exactly when mode is MOTOR_COMMAND
    mode: ControlMode
    task_name: str


class TickLoop:
    """Core tick loop for the control coordinator.

    Runs the deterministic control cycle:
    1. READ: Collect the latest readings of every robot
    2. COMPUTE: Run all active tasks
    3. ARBITRATE: Per-joint conflict resolution (highest priority wins)
    4. NOTIFY: Send preemption notifications to affected tasks
    5. WRITE: Send a complete command to every robot that has reported
    6. PUBLISH: Output aggregated JointState and the commanded positions

    Args:
        tick_rate: Control loop frequency in Hz
        hardware_lock: Lock protecting ``connections``
        tasks: Dict of task_name -> ControlTask
        task_lock: Lock protecting tasks dict
        joint_to_hardware: Dict mapping joint_name -> robot name
        publish_callback: Optional callback to publish the merged JointState
        publish_command_callback: Optional callback for commanded positions
        publish_tf_callback: Optional callback publishing tasks' measured frame poses as TF
        frame_pose_hz: Maximum rate for publish_tf_callback
        frame_id: Frame ID for published JointState
        log_ticks: Whether to log tick information
        connections: Robots driven through connection modules, by name.
        connection_command_callback: Called once per tick for each robot in
            ``connections`` that has reported, with (name, command by key)
        clock: ``wall`` ticks at ``tick_rate``. ``lockstep`` is for a robot that moves only
            when told to, such as a simulator stepped once per command: each new reading is
            ticked at the robot's own stamp (``JointState.ts``), and is *spent* by the first
            tick in which some task sends a command. A tick with nothing to send writes
            nothing, so the robot waits (does not step) until a task starts. Tasks get
            ``dt = 1 / tick_rate``, one robot step, so ``tick_rate`` must be its step rate.
    """

    def __init__(
        self,
        tick_rate: float,
        hardware_lock: threading.Lock,
        tasks: dict[TaskName, ControlTask],
        task_lock: threading.Lock,
        joint_to_hardware: dict[JointName, HardwareId],
        publish_callback: Callable[[JointState], None] | None = None,
        publish_tf_callback: Callable[[TFMessage], None] | None = None,
        frame_pose_hz: float = 30.0,
        frame_id: str = "coordinator",
        log_ticks: bool = False,
        publish_command_callback: Callable[[JointState], None] | None = None,
        connections: dict[str, ConnectionSource] | None = None,
        connection_command_callback: Callable[[str, dict[str, float]], None] | None = None,
        clock: TickClock = "wall",
    ) -> None:
        self._tick_rate = tick_rate
        self._clock: TickClock = clock
        # Lockstep: set when a reading arrives, a task may have a command (poke), or on stop.
        self._wake = threading.Event()
        self._t_now = 0.0
        self._connections: dict[str, ConnectionSource] = (
            connections if connections is not None else {}
        )
        self._connection_command_callback = connection_command_callback
        # Robots already told off for never reporting, so each is told off once.
        self._silence_logged: set[str] = set()
        self._started_at = time.monotonic()
        self._hardware_lock = hardware_lock
        self._tasks = tasks
        self._task_lock = task_lock
        self._joint_to_hardware = joint_to_hardware
        self._publish_callback = publish_callback
        self._publish_command_callback = publish_command_callback
        self._publish_tf_callback = publish_tf_callback
        self._frame_pose_period = 1.0 / frame_pose_hz if publish_tf_callback else 0.0
        self._last_frame_pose_time = float("-inf")
        self._frame_id = frame_id
        self._log_ticks = log_ticks

        self._stop_event = threading.Event()
        self._stop_event.set()  # Initially stopped
        self._tick_thread: threading.Thread | None = None
        self._last_tick_time: float = 0.0
        self._tick_count: int = 0
        self._joint_positions: dict[str, float] = {}

    @property
    def joint_positions(self) -> dict[str, float]:
        """Copy the latest tick snapshot; the stored dictionary is only replaced."""
        return self._joint_positions.copy()

    @property
    def tick_count(self) -> int:
        """Number of ticks since start."""
        return self._tick_count

    @property
    def is_running(self) -> bool:
        """Whether the tick loop is currently running."""
        return not self._stop_event.is_set()

    @property
    def clock(self) -> TickClock:
        return self._clock

    def now(self) -> float:
        """The time tasks are given: ``perf_counter`` on the wall clock, else the newest
        tick's robot stamp."""
        return time.perf_counter() if self._clock == "wall" else self._t_now

    def poke(self) -> None:
        """In lockstep, tick an unspent reading again: a task may have a command now."""
        self._wake.set()

    def start(self) -> None:
        """Start the tick loop in a daemon thread."""
        if not self._stop_event.is_set():
            logger.warning("TickLoop already running")
            return

        self._stop_event.clear()
        self._last_tick_time = time.perf_counter()
        self._tick_count = 0
        if self._clock == "lockstep":
            for source in self._connections.values():
                source.notify_on_reading(self._wake)

        self._tick_thread = threading.Thread(
            target=self._loop if self._clock == "wall" else self._lockstep_loop,
            name="ControlCoordinator-Tick",
            daemon=True,
        )
        self._tick_thread.start()
        if self._clock == "wall":
            logger.info(f"TickLoop started at {self._tick_rate}Hz")
        else:
            logger.info("TickLoop started in lockstep with the robots' readings")

    def stop(self) -> None:
        """Stop the tick loop."""
        self._stop_event.set()
        self._wake.set()
        if self._tick_thread and self._tick_thread.is_alive():
            self._tick_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        logger.info("TickLoop stopped")

    def _loop(self) -> None:
        """Main control loop - deterministic read → compute → arbitrate → write."""
        period_ns = round(1_000_000_000 / self._tick_rate)
        next_tick_time = time.perf_counter_ns()

        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception as e:
                logger.error(f"TickLoop tick error: {e}")

            # We simply increment the time from the last loop so we correct for long
            # sleeps (e.g. Mac OS typically oversleeps upto 25%).
            next_tick_time += period_ns
            sleep_ns = next_tick_time - time.perf_counter_ns()
            if sleep_ns > 0:
                time.sleep(sleep_ns / 1_000_000_000)
            else:
                # Over a full period behind, reset the timer.
                next_tick_time = time.perf_counter_ns()

    def _lockstep_loop(self) -> None:
        """Tick each new reading once, and an unspent one again on each ``poke``, until a
        task commands; between those, sleep until a reading or a poke arrives."""
        dt = 1.0 / self._tick_rate  # a command acts for one robot step
        spent: tuple[int, ...] | None = None
        seen: tuple[int, ...] | None = None
        while not self._stop_event.is_set():
            # Cleared before looking, so whatever arrives from here on ends the wait below.
            self._wake.clear()
            readings = self._readings()
            if readings is not None and readings[0] != spent:
                key, stamp = readings
                fresh = key != seen
                seen = key
                try:
                    if self._tick_at(stamp, dt, write_idle=False, publish_idle=fresh):
                        spent = key
                except Exception as e:
                    logger.error(f"TickLoop tick error: {e}")
            self._wake.wait()

    def _readings(self) -> tuple[tuple[int, ...], float] | None:
        """Each robot's reading count, and the newest robot stamp; None until all report."""
        with self._hardware_lock:
            sources = list(self._connections.values())
            if not sources or not all(source.ready_for_control() for source in sources):
                return None
            counts = [source.reading() for source in sources]
        return tuple(count for count, _ in counts), max(stamp for _, stamp in counts)

    def _tick(self) -> None:
        """Single tick on the wall clock: read → compute → arbitrate → route → write."""
        t_now = time.perf_counter()
        # The first tick has no previous one to measure from.
        dt = max(0.0, t_now - self._last_tick_time) if self._tick_count else 0.0
        self._last_tick_time = t_now
        self._tick_at(t_now, dt, write_idle=True, publish_idle=True)

    def _tick_at(self, t_now: float, dt: float, *, write_idle: bool, publish_idle: bool) -> bool:
        """Single tick at ``t_now``: read → compute → arbitrate → route → write.

        Args:
            t_now: The tick's time, on the scheduler's clock.
            dt: How long this tick's commands act, seconds.
            write_idle: Write to the robots even when no task sends a command (holding
                them); False leaves a stepped robot waiting.
            publish_idle: Publish the joint state even when no task sends a command.

        Returns:
            Whether some task sent a command.
        """
        self._t_now = t_now
        self._tick_count += 1

        joint_states = self._read_all_joints()
        state = CoordinatorState(
            joints=joint_states,
            t_now=t_now,
            dt=dt,
            sensors=self._read_all_sensors(),
        )

        # Keep task input and lifecycle changes from interleaving between
        # computing an output and publishing its post-arbitration action.
        with self._task_lock:
            commands = self._compute_all_tasks(state)
            joint_commands, preemptions = self._arbitrate(commands)
            self._notify_preemptions(preemptions)
            for task, _, output in commands:
                if output is None or (action := output.post_arbitration) is None:
                    continue
                if all(
                    joint in joint_commands
                    and joint_commands[joint][2] == task.name
                    and joint not in preemptions.get(task.name, {})
                    for joint in action.required_joints
                ):
                    try:
                        action.publish()
                    except Exception:
                        logger.exception("Post-arbitration publication failed", task=task.name)

        active = any(output is not None for _, _, output in commands)
        if not active and not write_idle:
            if publish_idle and self._publish_callback:
                self._publish_joint_state(joint_states)
            return False

        self._write_all_connections(joint_commands)

        if self._publish_callback:
            self._publish_joint_state(joint_states)

        if (
            self._publish_tf_callback
            and t_now - self._last_frame_pose_time >= self._frame_pose_period
        ):
            self._last_frame_pose_time = t_now
            self._publish_frame_poses(state)

        # Optional logging
        if self._log_ticks:
            busy = len({task.name for task, _, output in commands if output is not None})
            logger.debug(
                f"Tick {self._tick_count}: dt={dt:.4f}s, "
                f"{len(joint_states.joint_positions)} joints, "
                f"{busy} active tasks"
            )
        return active

    def _read_all_joints(self) -> JointStateSnapshot:
        """Merge every robot's latest joint readings into one snapshot.

        A robot whose readings stopped keeps its last joints in the snapshot.
        """
        snapshot = JointStateSnapshot(timestamp=time.time())
        with self._hardware_lock:
            for source in self._connections.values():
                joints = source.read_joints()
                snapshot.joint_positions.update(joints.joint_positions)
                snapshot.joint_velocities.update(joints.joint_velocities)
                snapshot.joint_efforts.update(joints.joint_efforts)
                snapshot.joint_command_interfaces.update(joints.joint_command_interfaces)
        return snapshot

    def _read_all_sensors(self) -> SensorStateSnapshot:
        """Collect the latest sensor readings from every connection."""
        readings: dict[str, dict[str, float]] = {}
        with self._hardware_lock:
            for source in self._connections.values():
                readings.update(source.read_sensors())
        return SensorStateSnapshot(readings=readings)

    def _compute_all_tasks(
        self, state: CoordinatorState
    ) -> list[tuple[ControlTask, ResourceClaim, JointCommandOutput | None]]:
        """Compute outputs from all active tasks with the task lock held."""
        results: list[tuple[ControlTask, ResourceClaim, JointCommandOutput | None]] = []

        self._joint_positions = state.joints.joint_positions.copy()
        for task in self._tasks.values():
            if not task.is_active():
                continue

            try:
                claim = task.claim()
                output = task.compute(state)
                # One task may command disjoint joint groups in different modes.
                # Normalize here so arbitration and preemption stay per task/joint.
                if isinstance(output, list):
                    results.extend((task, claim, command) for command in output)
                else:
                    results.append((task, claim, output))
            except Exception as e:
                logger.error(f"Task {task.name} compute error: {e}")

        return results

    def _arbitrate(
        self,
        commands: list[tuple[ControlTask, ResourceClaim, JointCommandOutput | None]],
    ) -> tuple[
        dict[str, tuple[float | MotorCommand, ControlMode, str]],
        dict[str, dict[str, str]],
    ]:
        """Per-joint arbitration with mode conflict detection.

        Returns:
            Tuple of:
            - joint_commands: {joint_name: (value, mode, task_name)}
            - preemptions: {preempted_task: {joint: winning_task}}
        """
        winners: dict[str, JointWinner] = {}  # joint_name -> current winner
        preemptions: dict[str, dict[str, str]] = {}  # loser_task -> {joint: winner_task}

        for task, claim, output in commands:
            if output is None:
                continue

            values = output.get_values()
            if values is None and output.mode is not ControlMode.MOTOR_COMMAND:
                continue

            for i, joint_name in enumerate(output.joint_names):
                # values is None here only for a MOTOR_COMMAND output.
                value = output.motor_command(i) if values is None else values[i]
                candidate = JointWinner(claim.priority, value, output.mode, task.name)

                # First claim on this joint
                if joint_name not in winners:
                    winners[joint_name] = candidate
                    continue

                current = winners[joint_name]

                # Lower priority loses - notify preemption
                if candidate.priority < current.priority:
                    preemptions.setdefault(task.name, {})[joint_name] = current.task_name
                    continue

                # Higher priority - take over
                if candidate.priority > current.priority:
                    preemptions.setdefault(current.task_name, {})[joint_name] = task.name
                    winners[joint_name] = candidate
                    continue

                # Same priority - check for mode conflict
                if candidate.mode != current.mode:
                    logger.warning(
                        f"Mode conflict on {joint_name}: {task.name} wants "
                        f"{candidate.mode.name}, but {current.task_name} wants "
                        f"{current.mode.name}. Dropping {task.name}."
                    )
                    preemptions.setdefault(task.name, {})[joint_name] = current.task_name
                # Same priority + same mode: first wins (keep current)

        # Convert to output format: joint -> (value, mode, task_name)
        joint_commands = {joint: (w.value, w.mode, w.task_name) for joint, w in winners.items()}

        return joint_commands, preemptions

    def _notify_preemptions(self, preemptions: dict[str, dict[str, str]]) -> None:
        """Notify preempted tasks by winning task with the task lock held."""
        for task_name, joint_winners in preemptions.items():
            task = self._tasks.get(task_name)
            if not task:
                continue

            # Group joints by winning task
            by_winner: dict[str, set[str]] = {}
            for joint, winner in joint_winners.items():
                if winner not in by_winner:
                    by_winner[winner] = set()
                by_winner[winner].add(joint)

            # Notify once per distinct winning task
            for winner, joints in by_winner.items():
                try:
                    task.on_preempted(
                        by_task=winner,
                        joints=frozenset(joints),
                    )
                except Exception as e:
                    logger.error(f"Error notifying {task_name} of preemption: {e}")

    def _publish_joint_commands(self, positions: dict[str, float]) -> None:
        """Publish the joint positions tasks commanded this tick, for recording.

        Args:
            positions: Each commanded joint's target position, in radians or
                metres, e.g. ``{"arm/joint1": 0.3}``. Nothing is sent when empty.
        """
        if not positions or self._publish_command_callback is None:
            return
        try:
            self._publish_command_callback(
                JointState(
                    ts=time.time(),
                    frame_id=self._frame_id,
                    name=list(positions),
                    position=list(positions.values()),
                    velocity=[],
                    effort=[],
                )
            )
        except Exception:
            logger.exception("Failed to publish joint commands")

    def _write_all_connections(
        self,
        joint_commands: dict[str, tuple[float | MotorCommand, ControlMode, str]],
    ) -> None:
        """Send every robot behind a connection module its complete command.

        Every robot that has reported gets one, every tick, whether or not a
        task drives it, so its connection module's deadman never fires while
        the coordinator runs. One whose readings are stale gets none.
        """
        publish = self._connection_command_callback
        if publish is None:
            return
        now = time.monotonic()
        positions: dict[str, float] = {}
        with self._hardware_lock:
            for name, source in self._connections.items():
                if not source.ready_for_control(now):
                    self._note_silence(name, source, now)
                    continue
                winners = {
                    joint: (value, mode)
                    for joint, (value, mode, _) in joint_commands.items()
                    if self._joint_to_hardware.get(joint) == name
                }
                for joint in source.joint_names:
                    if joint not in winners:
                        continue
                    value, mode = winners[joint]
                    if isinstance(value, MotorCommand):
                        if value.position is not None:
                            positions[joint] = value.position
                    elif mode in _POSITION_MODES:
                        positions[joint] = value
                try:
                    publish(name, source.command(winners))
                except Exception as e:
                    logger.error(f"Failed to send a command to {name}: {e}")
        self._publish_joint_commands(positions)

    def _note_silence(self, name: str, source: ConnectionSource, now: float) -> None:
        """Log once that a robot has never reported, naming its silent ports and the likely cause.

        Nothing is logged until ten reading timeouts after start, nor for a
        robot that reported and then went quiet: its connection module's
        deadman halts it.
        """
        if name in self._silence_logged or now - self._started_at < 10 * source.reading_timeout_s:
            return
        silent = source.unreported()
        if not silent:
            return
        self._silence_logged.add(name)
        ports = ", ".join(f"{name}_{kind}" for kind in silent)
        theirs = ", ".join(silent)
        onto = "it" if len(silent) == 1 else "them"
        logger.error(
            f"robot {name!r} has not reported on {ports}; is the connection module's {theirs} "
            f"remapped onto {onto}?"
        )

    def _publish_joint_state(self, snapshot: JointStateSnapshot) -> None:
        """Publish an aggregate only after every connection's initial readings are complete."""
        if any(source.unreported() for source in self._connections.values()):
            return
        reported = (
            snapshot.joint_positions.keys()
            | snapshot.joint_velocities.keys()
            | snapshot.joint_efforts.keys()
        )
        if any(
            not reported.issuperset(source.joint_names) for source in self._connections.values()
        ):
            return
        names = list(snapshot.joint_positions.keys())
        msg = JointState(
            ts=snapshot.timestamp,
            frame_id=self._frame_id,
            name=names,
            position=[snapshot.joint_positions[n] for n in names],
            velocity=[snapshot.joint_velocities.get(n, 0.0) for n in names],
            effort=[snapshot.joint_efforts.get(n, 0.0) for n in names],
        )
        if self._publish_callback:
            self._publish_callback(msg)

    def _publish_frame_poses(self, state: CoordinatorState) -> None:
        """Publish each task's measured frame poses (FK on this tick's joints) as TF."""
        with self._task_lock:
            tasks = list(self._tasks.values())
        poses: dict[str, PoseStamped] = {}
        for task in tasks:
            poses.update(task.measured_frame_poses(state))
        if not poses or self._publish_tf_callback is None:
            return
        ts = state.joints.timestamp
        self._publish_tf_callback(
            TFMessage(
                *(
                    Transform(
                        translation=pose.position,
                        rotation=pose.orientation,
                        # IK solvers return world coordinates (base pose applied), but
                        # stamp them with the base link's name.
                        frame_id="world",
                        child_frame_id=frame,
                        ts=ts,
                    )
                    for frame, pose in poses.items()
                )
            )
        )
