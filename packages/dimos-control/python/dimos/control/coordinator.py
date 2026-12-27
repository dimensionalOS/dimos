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

"""ControlCoordinator module.

Centralized control coordinator that replaces per-driver/per-controller
loops with a single deterministic tick-based system.

Features:
- Single tick loop (read -> compute -> arbitrate -> route -> write)
- Per-joint arbitration (highest priority wins)
- Mode conflict detection
- Partial command support (hold last value)
- Aggregated preemption notifications
"""

from contextlib import suppress
from dataclasses import dataclass, field
import functools
import inspect
import os
from pathlib import Path
import threading
import time
from typing import TYPE_CHECKING, Any
from urllib.parse import quote

from reactivex.disposable import Disposable

from dimos.control.components import HardwareId, JointName, TaskName
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import COMMAND_PORTS, READING_PORTS, ConnectionSource
from dimos.control.routing import Routing
from dimos.control.task import ControlTask
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JointTrajectoryTask,
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.control.tick_loop import TickLoop
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping

    from dimos.core.stream import Stream

logger = setup_logger()

# A coordinator's emergency stop is latched while the run's log folder has the file with
# this prefix and the coordinator's name.
ESTOP_FILE_PREFIX = "estop-"
# A test looks for this in the log of a run.
ESTOP_KEPT = "E-STOP was latched before this coordinator started, and still is"


@dataclass
class TaskConfig:
    """Configuration for a registered control task."""

    name: str
    type: str = "trajectory"
    joint_names: list[str] = field(default_factory=list)
    priority: int = 10
    auto_start: bool = False
    params: dict[str, Any] = field(default_factory=dict)
    stream_bind: dict[str, str] = field(default_factory=dict)


class ControlCoordinatorConfig(ModuleConfig):
    """Configuration for the ControlCoordinator."""

    tick_rate: float = 100.0
    publish_joint_state: bool = True
    joint_state_frame_id: str = "coordinator"
    publish_frame_poses: bool = False
    frame_pose_hz: float = 30.0
    log_ticks: bool = False
    tasks: list[TaskConfig] = field(default_factory=lambda: [])
    # The connection declarations used by blueprint assembly. Ports select
    # transports, never capabilities; each source needs exactly one declaration.
    connections: list[ConnectionConfig] = field(default_factory=list)
    # How old a robot's newest reading may be, in seconds, before it is no
    # longer commanded.
    reading_timeout_s: float = 0.2
    # Joints, named "<robot>/<joint>", whose connection commands zero
    # stiffness. The connection keeps those gains; this declaration only
    # lets tasks that require zero stiffness (hand guiding) accept the robot.
    zero_stiffness_joints: list[str] = field(default_factory=lambda: [])


class ControlCoordinator(Module):
    """Centralized control coordinator with per-joint arbitration.

    The coordinator is normally used as a DimOS blueprint module. Robots and
    control tasks are described declaratively in ``ControlCoordinatorConfig``
    and set up when the module starts.

    Per tick, the coordinator:
    1. Reads the latest readings of every robot
    2. Runs active tasks
    3. Arbitrates conflicting commands per joint (highest priority wins)
    4. Sends each robot its complete command
    5. Publishes the aggregated canonical joint state

    Each robot sits behind a ``ConnectionModule`` and is driven through ports
    on a coordinator subclass named ``<robot>_<kind>``, which the blueprint
    remaps onto the connection module's ports::

        class Go2Coordinator(ControlCoordinator):
            go2_velocity_command: Out[JointState]
            go2_joint_state: In[JointState]

        autoconnect(Go2Coordinator.blueprint(connections=[declaration]),
                    Go2Connection.blueprint(**declaration.model_dump())).remappings([
            (Go2Connection, "velocity_command", "go2_velocity_command"),
            (Go2Coordinator, "go2_joint_state", "joint_state"),
        ])

    The kinds are listed in ``connection_source.COMMAND_PORTS`` and
    ``READING_PORTS``. Joints, interfaces and bounds come from the same
    ``config.connections`` declarations supplied to the connections. Ports do
    not grant capabilities. Velocity-only joints no task drives get zero. A robot is
    commanded every tick once it has reported, and not while its newest
    reading is older than ``config.reading_timeout_s``. In a fleet, each
    connection module sets ``frame_id_prefix`` to its robot's name so
    readings are told apart.

    Key design decisions:
    - Joint-centric commands (not hardware-centric)
    - Per-joint arbitration (not per-hardware)
    - Centralized time (tasks use state.t_now, never time.time())
    - Partial commands OK (joints no task drives are held)
    - Aggregated preemption (one notification per task per tick)
    """

    config: ControlCoordinatorConfig

    # Output: Aggregated joint state for external consumers
    coordinator_joint_state: Out[JointState]
    # Intended position-command updates for recording.
    coordinator_joint_command: Out[JointState]

    # Input: Streaming joint commands for real-time control
    joint_command: In[JointState]

    # Input: Streaming twist commands for velocity-commanded platforms
    twist_command: In[Twist]

    # Input: Normalized gripper opening (0.0 closed, 1.0 open).
    gripper_command: In[Float32]

    # Arming and dry-run are one-shot RPCs, not streams.

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)

        # Guards _connections, _command_ports, _joint_to_hardware and _estopped.
        self._hardware_lock = threading.Lock()

        # Joint -> robot name, filled on start.
        self._joint_to_hardware: dict[JointName, HardwareId] = {}

        # Registered tasks
        self._tasks: dict[TaskName, ControlTask] = {}
        self._task_lock = threading.Lock()
        self._trajectory_task: JointTrajectoryTask | None = None

        # Card-declared stream routes, keyed by the port stream_bind resolved to:
        # port -> (task, bound handler, routing). Guarded by _task_lock; entries
        # are added/pruned with their task.
        self._routes: dict[str, list[tuple[ControlTask, Callable[[Any, float], Any], Routing]]] = {}

        # Card-declared command names per task, keyed by task name.
        # Guarded by _task_lock; added/pruned with their task.
        self._task_commands: dict[TaskName, frozenset[str]] = {}

        # Robots driven through connection modules, by name, and each one's
        # command ports by kind. Filled on start; guarded by _hardware_lock.
        self._connections: dict[str, ConnectionSource] = {}
        self._command_ports: dict[str, dict[str, Out[Any]]] = {}
        # While set, robots behind connection modules are sent nothing. Guarded by
        # _hardware_lock, and written only with _estop_lock held as well.
        self._estopped = False
        # While set, a task added is emergency-stopped too. Guarded by _task_lock.
        self._tasks_estopped = False
        # Held through each set_estop, so a stop and a clear never overlap.
        self._estop_lock = threading.Lock()

        # Tick loop (created on start)
        self._tick_loop: TickLoop | None = None

        # Subscription handles for card-routed streams, keyed by stream name
        self._stream_unsubs: dict[str, Callable[[], None]] = {}
        self._subscribe_lock = threading.Lock()

        logger.info(f"ControlCoordinator initialized at {self.config.tick_rate}Hz")

    def _setup_from_config(self) -> None:
        """Create tasks from config (called on start)."""
        tasks_added: list[TaskName] = []

        try:
            for task_cfg in self.config.tasks:
                task = self._create_task_from_config(task_cfg)
                if self.add_task(task, task_type=task_cfg.type, stream_bind=task_cfg.stream_bind):
                    tasks_added.append(task.name)
                if task_cfg.auto_start:
                    self.task_invoke(task.name, "start")

        except Exception:
            for task_name in tasks_added:
                with suppress(Exception):
                    self.remove_task(task_name)
            raise

    def _create_task_from_config(self, cfg: TaskConfig) -> ControlTask:
        """Create a control task from config via the task registry."""
        from dimos.control.tasks.registry import control_task_registry

        return control_task_registry.create(
            cfg.type,
            cfg,
            connections=self._connections,
        )

    def _frame_pose_port(self) -> Out[TFMessage]:
        port = getattr(self, "tf", None)
        if isinstance(port, Out):
            return port
        raise ValueError(
            "publish_frame_poses is on but the coordinator has no tf output — "
            "add `tf: Out[TFMessage]` to your coordinator subclass"
        )

    def _connect_robots(self) -> None:
        """Set up each robot this coordinator's ports name, and listen on its reading ports.

        Raises:
            ValueError: If a port named ``<robot>_<kind>`` carries the wrong
                message, or a robot cannot be driven (see ``ConnectionSource``).
        """
        commands = _robot_ports(self.outputs, COMMAND_PORTS)
        readings = _robot_ports(self.inputs, READING_PORTS)
        robots = list(dict.fromkeys((*commands, *readings)))
        if not robots:
            if self.config.connections:
                raise ValueError("connection declarations require matching robot ports")
            return
        declarations = {config.source: config for config in self.config.connections}
        if len(declarations) != len(self.config.connections) or declarations.keys() != set(robots):
            raise ValueError(
                "robot ports require exactly one matching connection declaration per source"
            )
        with self._hardware_lock:
            for robot in robots:
                source = ConnectionSource(
                    declarations[robot],
                    commands.get(robot, []),
                    readings.get(robot, []),
                    self.config.reading_timeout_s,
                    zero_stiffness_joints=[
                        joint
                        for joint in self.config.zero_stiffness_joints
                        if joint.startswith(f"{robot}/")
                    ],
                )
                self._connections[robot] = source
                self._command_ports[robot] = {
                    kind: self.outputs[f"{robot}_{kind}"] for kind in source.command_ports
                }
                for joint in source.joint_names:
                    self._joint_to_hardware[joint] = robot
        declared = {joint for source in self._connections.values() for joint in source.joint_names}
        unknown = set(self.config.zero_stiffness_joints) - declared
        if unknown:
            raise ValueError(
                f"zero-stiffness joints belong to no robot driven here: {sorted(unknown)}"
            )

        for robot, source in self._connections.items():
            for kind in source.reading_ports:
                handler = functools.partial(source.on_message, kind)
                port = self.inputs[f"{robot}_{kind}"]
                self.register_disposable(Disposable(port.subscribe(handler)))
        logger.info(f"Driving robots through connection modules: {robots}")

    def _publish_command(self, robot: str, values: dict[str, float]) -> None:
        """Send one robot its command for this tick. Called by the tick loop,
        which holds ``_hardware_lock``."""
        if self._estopped:
            return
        source = self._connections[robot]
        ports = self._command_ports[robot]
        for out in source.command_messages(values, time.time()):
            ports[out.port].publish(out.message)

    @rpc
    def list_hardware(self) -> list[str]:
        """List the robots this coordinator drives, by name."""
        with self._hardware_lock:
            return list(self._connections)

    @rpc
    def list_joints(self) -> list[str]:
        """List all joint names across all robots."""
        with self._hardware_lock:
            return list(self._joint_to_hardware.keys())

    @rpc
    def get_joint_positions(self) -> dict[str, float]:
        """Return the latest tick's joint positions without polling hardware."""
        return self._tick_loop.joint_positions if self._tick_loop is not None else {}

    @rpc
    def execute_trajectory(self, trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        """Execute a trajectory through the coordinator's sole trajectory task."""
        with self._task_lock:
            if self._trajectory_task is None:
                return TrajectoryExecutionResult(
                    TrajectoryExecutionStatus.NO_TRAJECTORY_TASK,
                    "Control coordinator has no trajectory task",
                )
            return self._trajectory_task.execute(trajectory, self.get_joint_positions())

    @rpc
    def cancel_trajectory(self) -> TrajectoryCancellationResult:
        """Cancel the trajectory under the same lock used to accept submissions."""
        with self._task_lock:
            if self._trajectory_task is None:
                return TrajectoryCancellationResult(
                    TrajectoryCancellationStatus.NO_TRAJECTORY_TASK,
                    "Control coordinator has no trajectory task",
                )
            return self._trajectory_task.cancel()

    @rpc
    def add_task(
        self,
        task: ControlTask,
        task_type: str | None = None,
        stream_bind: dict[str, str] | None = None,
    ) -> bool:
        """Register a task; ``task_type`` binds its card's input streams (if any).

        ``stream_bind`` remaps those inputs to other ports (see ``TaskConfig``).
        """
        if not isinstance(task, ControlTask):
            raise TypeError("task must implement ControlTask")
        if task_type is None and stream_bind:
            raise ValueError(
                f"task {task.name!r} was given stream_bind {sorted(stream_bind)} but no "
                "task_type; the inputs it remaps come from the type's card, so pass task_type"
            )

        with self._task_lock:
            if task.name in self._tasks:
                logger.warning(f"Task {task.name} already registered")
                return False
            if self._tasks_estopped:
                task.set_estop(True)
            if isinstance(task, JointTrajectoryTask):
                if self._trajectory_task is not None:
                    raise ValueError("ControlCoordinator supports exactly one JointTrajectoryTask")
                self._trajectory_task = task
            if task_type is not None:
                try:
                    self._register_routes(task, task_type, stream_bind)
                    self._task_commands[task.name] = self._commands_for(task_type)
                except Exception:
                    if task is self._trajectory_task:
                        self._trajectory_task = None
                    raise
            else:
                self._task_commands[task.name] = frozenset()
            self._tasks[task.name] = task
            logger.info(f"Added task {task.name}")
        self._sync_stream_subscriptions()
        return True

    @rpc
    def remove_task(self, task_name: TaskName) -> bool:
        """Remove a task by name."""
        with self._task_lock:
            task = self._tasks.pop(task_name, None)
            if task is None:
                return False
            for entries in self._routes.values():
                entries[:] = [entry for entry in entries if entry[0] is not task]
            self._task_commands.pop(task_name, None)
            if task is self._trajectory_task:
                self._trajectory_task = None
            logger.info(f"Removed task {task_name}")
        self._sync_stream_subscriptions()
        return True

    def _register_routes(
        self, task: ControlTask, task_type: str, stream_bind: dict[str, str] | None = None
    ) -> None:
        # Inline: importing the registry runs task-manifest discovery at import time.
        from dimos.control.tasks.registry import control_task_registry

        bindings = control_task_registry.bindings_for(task_type)
        if not bindings.consumes and task_type.lower() not in control_task_registry.available():
            # Distinct from a card-less-but-known type (e.g. trajectory): an
            # unknown type usually means a typo or a missing manifest.
            logger.warning(
                "Task added with unknown task_type; no stream routing set up "
                "(typo, or missing task manifest?)",
                task_name=task.name,
                task_type=task_type,
            )

        where = f"task {task.name!r} (type {task_type!r})"
        binds = stream_bind or {}
        inputs = {binding.stream for binding in bindings.consumes}
        unknown = sorted(set(binds) - inputs)
        if unknown:
            raise ValueError(
                f"{where}: stream_bind key(s) {unknown} are not card inputs {sorted(inputs)}"
            )

        ports = {name: binds.get(name, name) for name in inputs}
        # All ports first: one typo must not leave the task half-wired.
        for port in ports.values():
            if not isinstance(getattr(self, port, None), In):
                raise ValueError(
                    f"{where}: this coordinator has no input port {port!r} — add "
                    f"`{port}: In[...]` to your coordinator subclass, or fix the stream_bind entry"
                )

        for binding in bindings.consumes:
            port = ports[binding.stream]
            handler = getattr(task, binding.handler, None)
            if not callable(handler):
                raise TypeError(
                    f"{where}: card binds stream {binding.stream!r} to handler "
                    f"{binding.handler!r}, but the task has no callable {binding.handler!r}"
                )
            if binding.routing is Routing.DIRECT:
                sharing = [t.name for t, _h, r in self._routes.get(port, ()) if r is Routing.DIRECT]
                if sharing:
                    logger.warning(
                        "Port already has a 'direct' task; both get every message. "
                        "stream_bind can give them separate ports",
                        stream=port,
                        task_name=task.name,
                        also_bound=sharing,
                    )
            self._routes.setdefault(port, []).append((task, handler, binding.routing))

    def _commands_for(self, task_type: str) -> frozenset[str]:
        """The command names the task type declares in its TASK_EXPOSES card."""
        # Inline: importing the registry runs task-manifest discovery at import time.
        from dimos.control.tasks.registry import control_task_registry

        return control_task_registry.bindings_for(task_type).exposes

    def _sync_stream_subscriptions(self) -> None:
        """Subscribe streams that gained consumers; drop those whose last consumer left.

        A consumer is a card-declared task route. The whole compute+apply runs under
        ``_subscribe_lock`` (with ``_task_lock`` taken inside it) so concurrent
        syncs cannot apply a stale ``active`` set last. No code path acquires
        ``_subscribe_lock`` while holding ``_task_lock``.
        """
        with self._subscribe_lock:
            if not (self._tick_loop and self._tick_loop.is_running):
                return
            with self._task_lock:
                active = {stream for stream, entries in self._routes.items() if entries}

            for stream in active - self._stream_unsubs.keys():
                try:
                    unsub = getattr(self, stream).subscribe(self._make_stream_cb(stream))
                except Exception:
                    logger.warning(
                        "Tasks are bound to a stream but the coordinator could not "
                        "subscribe to it; use task_invoke RPC or set transport via blueprint",
                        stream=stream,
                        exc_info=True,
                    )
                    continue
                self._stream_unsubs[stream] = unsub
                logger.info("Subscribed to stream for card-bound tasks", stream=stream)
            for stream in self._stream_unsubs.keys() - active:
                self._stream_unsubs.pop(stream)()
                logger.info(
                    "Unsubscribed from stream; last card-bound consumer removed", stream=stream
                )

    def _make_stream_cb(self, stream: str) -> "Callable[[Any], None]":
        def _on_message(msg: Any) -> None:
            self._dispatch(stream, msg)

        return _on_message

    @rpc
    def get_task(self, task_name: TaskName) -> ControlTask | None:
        """Get a task by name."""
        with self._task_lock:
            return self._tasks.get(task_name)

    @rpc
    def list_tasks(self) -> list[str]:
        """List registered task names."""
        with self._task_lock:
            return list(self._tasks.keys())

    @rpc
    def get_active_tasks(self) -> list[str]:
        """List currently active task names."""
        with self._task_lock:
            return [name for name, task in self._tasks.items() if task.is_active()]

    def _dispatch(self, stream: str, msg: Any) -> None:
        """Deliver a stream message to its card-routed tasks per each entry's routing rule.

        BROADCAST and DIRECT are ungated, so only CLAIM_OVERLAP appears below.
        """
        t_now = time.perf_counter()
        with self._task_lock:
            entries = self._routes.get(stream)
            if not entries:
                return

            claimable: set[str] | None = None

            for task, handler, routing in entries:
                if routing is Routing.CLAIM_OVERLAP:
                    if claimable is None:
                        claimable = set(getattr(msg, "name", ()) or ())
                    if not claimable or not (task.claim().joints & claimable):
                        continue
                try:
                    handler(msg, t_now)
                except Exception:
                    logger.exception(
                        "Stream handler raised on task",
                        handler=handler.__name__,
                        task_name=task.name,
                        stream=stream,
                    )

    @rpc
    def set_estop(self, estopped: bool) -> bool:
        """Emergency-stop every robot this coordinator drives, or clear the stop.

        Stopping sends nothing more to any robot; each robot is halted by its
        connection module's deadman within its timeout once commands stop.
        The tasks are told and are still computed: each decides what it drops
        and what it resumes on a clear (``ControlTask.set_estop``). Clearing
        tells the tasks and commands each robot once it reports again, held
        where that reading has it. Clearing when no stop is in force does
        nothing. Calls run one at a time.

        In a run the stop outlives a restart of this module, also one after
        its worker died: the coordinator that starts in its place is stopped
        until it is cleared. A new run starts clear.

        Args:
            estopped: True to stop, False to clear.

        Raises:
            OSError: If the file that keeps the stop for a restart cannot be
                written, looked for or removed. A stop is in force all the
                same, but a restart would clear it. A clear did not happen.
            Exception: What a task raised in its ``set_estop``. A stop is in
                force all the same, also after a restart. A clear did not
                happen, and the tasks are stopped again.
        """
        file = self._estop_file()
        with self._estop_lock:
            if estopped:
                logger.warning("E-STOP latched at coordinator")
                self._latch_estop(file)
            elif self._estopped or self._estop_is_kept():
                # Also a stop that is only in the file: a coordinator serves calls before
                # it is started, and latches the stop of the one before it in its start.
                # The tasks are neither ticked nor given anything until the clear is through
                # or they are stopped again: a trajectory taken in between would be run
                # with nothing sent, or dropped.
                with self._task_lock:
                    try:
                        self._set_tasks_estop(False)
                        # Only once every task is cleared: a stop that stays in force here
                        # must stay in force for a restart.
                        if file is not None:
                            file.unlink(missing_ok=True)
                    except Exception:
                        # Not cleared: the robots are still sent nothing. Their tasks are
                        # stopped again, and what fails in that is in the log.
                        with suppress(Exception):
                            self._set_tasks_estop(True)
                        raise
                with self._hardware_lock:
                    for connection in self._connections.values():
                        connection.drop_holds()
                    self._estopped = False
                logger.warning("E-STOP cleared at coordinator")
        return True

    def _latch_estop(self, file: Path | None) -> None:
        """Send the robots nothing more, keep that in ``file`` for a restart, then stop the tasks.

        Raises:
            OSError: If ``file`` cannot be written. The robots are sent nothing
                and the tasks are told all the same.
            Exception: What a task raised. The robots are sent nothing all the
                same, also after a restart.
        """
        try:
            # The tick loop sends while holding this lock, so a tick already
            # sending finishes first, and none sends after.
            with self._hardware_lock:
                self._estopped = True
                # Before the tasks are told, and without their lock: a worker that hangs
                # or dies in the code of a task is restarted, and the coordinator in its
                # place must be stopped too. That comes before what a task does until it
                # is told. No tick starts under this lock, but the tick under way ends,
                # and a task still takes a trajectory, which it drops when it is told.
                if file is not None:
                    file.touch()
        except OSError as error:
            # What a task raises here is in the log. The caller has to learn of the
            # file: an operator would rely on the stop.
            with suppress(Exception), self._task_lock:
                self._set_tasks_estop(True)
            raise OSError(
                "E-STOP is latched, but a restart of this coordinator would "
                f"clear it: {file} cannot be written"
            ) from error
        with self._task_lock:
            self._set_tasks_estop(True)

    def _estop_file(self) -> Path | None:
        """The file that is there while the stop is latched, or None outside a run.

        A restarted coordinator is a new object in a new process, so only
        something outside the process can tell it of the stop. A new run has
        a new log folder, so it starts clear.
        """
        # Set by `dimos run`. A worker has it from the process that started it.
        folder = os.environ.get("DIMOS_RUN_LOG_DIR")
        if not folder:
            return None
        name = self.config.instance_name or type(self).__name__
        # An instance in a namespace has a "/" in its name.
        return Path(folder) / f"{ESTOP_FILE_PREFIX}{quote(name, safe='')}"

    def _estop_is_kept(self) -> bool:
        """Whether a coordinator of this name was stopped in this run, and not cleared.

        Raises:
            OSError: If that cannot be told. A coordinator that cannot rule
                out a stop must not start.
        """
        file = self._estop_file()
        if file is None:
            return False
        try:
            # Not exists(), which is False for a file it is not allowed to look for.
            file.stat()
        except FileNotFoundError:
            return False
        return True

    def _set_tasks_estop(self, estopped: bool) -> None:
        """Call ``set_estop(estopped)`` on every task, and on tasks added later.

        Caller must hold ``_task_lock``.

        Raises:
            Exception: What the first task that failed raised, once every task
                was called. A task that fails keeps the stop from no other.
        """
        failure: Exception | None = None
        self._tasks_estopped = estopped
        for name, task in self._tasks.items():
            try:
                task.set_estop(estopped)
            except Exception as error:
                logger.exception("Task raised in set_estop", task_name=name, estopped=estopped)
                if failure is None:
                    failure = error
        if failure is not None:
            raise failure

    @rpc
    def set_activated(self, engaged: bool) -> None:
        """Arm/disarm every task whose card declares ``arm`` / ``disarm``."""
        method = "arm" if engaged else "disarm"
        with self._task_lock:
            for name, task in self._tasks.items():
                if method not in self._task_commands.get(name, frozenset()):
                    continue
                try:
                    self._invoke_declared(task, name, method, {})
                except Exception:
                    logger.exception(
                        "Activation command raised on task", method=method, task_name=name
                    )

    @rpc
    def set_dry_run(self, enabled: bool) -> None:
        """Toggle dry-run on every task whose card declares ``set_dry_run``."""
        with self._task_lock:
            for name, task in self._tasks.items():
                if "set_dry_run" not in self._task_commands.get(name, frozenset()):
                    continue
                try:
                    self._invoke_declared(task, name, "set_dry_run", {"enabled": enabled})
                except Exception:
                    logger.exception("set_dry_run() raised on task", task_name=name)

    @rpc
    def reset_runtime_state(self, reactivate: bool | None = None) -> dict[str, bool]:
        """Reset transient state on tasks whose card declares ``reset_runtime_state``.

        This is meant for simulation/runtime discontinuities such as MuJoCo
        respawn, where task histories and latched commands must be cleared
        without tearing down the coordinator. The result covers declaring
        tasks only.
        """
        results: dict[str, bool] = {}
        with self._task_lock:
            for name, task in self._tasks.items():
                if "reset_runtime_state" not in self._task_commands.get(name, frozenset()):
                    continue
                try:
                    results[name] = bool(
                        self._invoke_declared(
                            task, name, "reset_runtime_state", {"reactivate": reactivate}
                        )
                    )
                except Exception:
                    logger.exception("reset_runtime_state() raised on task", task_name=name)
                    results[name] = False
        return results

    @rpc
    def task_invoke(
        self, task_name: TaskName, method: str, kwargs: dict[str, Any] | None = None
    ) -> Any:
        """Invoke a task command. Pass t_now=None to auto-inject current time.

        Commands declared in the task's TASK_EXPOSES card are validated
        against the method's own signature before dispatch; a bad kwarg name
        or missing required argument raises to the caller. Undeclared methods
        still dispatch exactly as before but log a nudge to declare them.
        """
        with self._task_lock:
            task = self._tasks.get(task_name)
            if task is None:
                logger.warning(f"Task {task_name} not found")
                return None

            kwargs = dict(kwargs or {})

            # Auto-inject t_now if requested (None means "use current time")
            if "t_now" in kwargs and kwargs["t_now"] is None:
                kwargs["t_now"] = time.perf_counter()

            if method in self._task_commands.get(task_name, frozenset()):
                return self._invoke_declared(task, task_name, method, kwargs)

            if not hasattr(task, method):
                raise AttributeError(
                    f"task_invoke({task_name!r}, {method!r}): task has no such method; "
                    f"declared commands: {sorted(self._task_commands.get(task_name, frozenset()))}"
                )
            # TODO: Make TASK_EXPOSES an enforced RPC allowlist after migrating callers
            # that rely on reflective access to undeclared task methods.
            logger.warning(
                "undeclared task_invoke; declare it in TASK_EXPOSES",
                task_name=task_name,
                method=method,
            )
            return getattr(task, method)(**kwargs)

    def _invoke_declared(
        self, task: ControlTask, task_name: TaskName, method: str, kwargs: dict[str, Any]
    ) -> Any:
        """Bind ``kwargs`` to the command's own signature, then dispatch.

        Caller must hold ``_task_lock``. A bad kwarg name or missing required
        argument raises a ``TypeError`` naming the task, command, and the
        offending argument; it propagates to the RPC caller.
        """
        handler = getattr(task, method)
        sig = inspect.signature(handler)
        where = f"task_invoke({task_name!r}, {method!r})"
        # ``bind`` reports a missing required arg before an unexpected one, so
        # name unexpected kwargs explicitly — a typo'd kwarg must be visible.
        accepts_var_kw = any(
            p.kind is inspect.Parameter.VAR_KEYWORD for p in sig.parameters.values()
        )
        if not accepts_var_kw:
            unexpected = [name for name in kwargs if name not in sig.parameters]
            if unexpected:
                raise TypeError(
                    f"{where}: unexpected argument(s) {unexpected}; accepts {list(sig.parameters)}"
                )
        try:
            bound = sig.bind(**kwargs)
        except TypeError as exc:
            raise TypeError(f"{where}: {exc}") from exc
        return handler(*bound.args, **bound.kwargs)

    @rpc
    def describe_task(self, task_name: TaskName) -> dict[str, Any] | None:
        """Describe a task's declared commands and stream routes.

        Each declared command reports its live signature (rendered string
        plus parameter names) — the method signature is the argument
        contract. Returns ``{"task", "commands": {name: {"signature",
        "params"}}, "streams": [(stream, routing), ...]}`` or ``None`` for
        an unknown task.
        """
        with self._task_lock:
            task = self._tasks.get(task_name)
            if task is None:
                return None
            commands: dict[str, Any] = {}
            for name in sorted(self._task_commands.get(task_name, frozenset())):
                handler = getattr(task, name, None)
                if not callable(handler):
                    continue
                sig = inspect.signature(handler)
                commands[name] = {"signature": str(sig), "params": list(sig.parameters)}
            streams = sorted(
                (stream, routing.value)
                for stream, entries in self._routes.items()
                for entry_task, _handler, routing in entries
                if entry_task is task
            )
            return {"task": task_name, "commands": commands, "streams": streams}

    @rpc
    def start(self) -> None:
        """Start the coordinator control loop."""
        if self._tick_loop and self._tick_loop.is_running:
            logger.warning("Coordinator already running")
            return

        if type(self) is not ControlCoordinator and self.config.instance_name is None:
            logger.warning(
                f"Coordinator subclass {type(self).__name__} has no instance_name, so it "
                f"serves RPCs under '{type(self).__name__}' — the shipped clients look for "
                "'ControlCoordinator'. Pass instance_name='ControlCoordinator' in the blueprint."
            )

        # First, so that a coordinator that cannot tell has started nothing. Under the
        # lock, so a clear that arrives now is not undone.
        with self._estop_lock:
            if self._estop_is_kept():
                logger.warning(ESTOP_KEPT)
                # The file is there.
                self._latch_estop(None)

        super().start()

        self._connect_robots()

        if self.config.tasks:
            self._setup_from_config()

        # Create and start tick loop
        publish_cb = (
            self.coordinator_joint_state.publish if self.config.publish_joint_state else None
        )
        self._tick_loop = TickLoop(
            tick_rate=self.config.tick_rate,
            hardware_lock=self._hardware_lock,
            tasks=self._tasks,
            task_lock=self._task_lock,
            joint_to_hardware=self._joint_to_hardware,
            publish_callback=publish_cb,
            publish_command_callback=self.coordinator_joint_command.publish,
            publish_tf_callback=self._frame_pose_port().publish
            if self.config.publish_frame_poses
            else None,
            frame_pose_hz=self.config.frame_pose_hz,
            frame_id=self.config.joint_state_frame_id,
            log_ticks=self.config.log_ticks,
            connections=self._connections,
            connection_command_callback=self._publish_command,
        )
        self._tick_loop.start()

        # Subscribe only streams that registered tasks' cards consume.
        self._sync_stream_subscriptions()

        # Arming + dry-run are RPC-only; no stream subscription here.

        logger.info(f"ControlCoordinator started at {self.config.tick_rate}Hz")

    @rpc
    def stop(self) -> None:
        """Stop the coordinator."""
        logger.info("Stopping ControlCoordinator...")

        # Route/command tables are kept: they track _tasks, which survives stop(),
        # and add_task() skips known names so a restart would never rebuild them.
        with self._subscribe_lock:
            for unsub in self._stream_unsubs.values():
                unsub()
            self._stream_unsubs.clear()

        if self._tick_loop:
            self._tick_loop.stop()

        super().stop()
        logger.info("ControlCoordinator stopped")

    @rpc
    def get_tick_count(self) -> int:
        """Get the number of ticks since start."""
        return self._tick_loop.tick_count if self._tick_loop else 0


def _robot_ports(
    ports: "Mapping[str, Stream[Any]]", kinds: "Mapping[str, type]"
) -> dict[str, list[str]]:
    """The kinds of port in ``ports`` named ``<robot>_<kind>``, by robot.

    Args:
        ports: A module's input or output ports, by name.
        kinds: The kinds to look for, each with the message its port must carry.

    Raises:
        ValueError: If a port named for a kind carries another message.
    """
    found: dict[str, list[str]] = {}
    for name, port in ports.items():
        for kind, message in kinds.items():
            robot = name.removesuffix(f"_{kind}")
            if robot == name or not robot:
                continue
            if port.type is not message:
                raise ValueError(
                    f"port {name!r} is robot {robot!r}'s {kind}, so it must carry "
                    f"{message.__name__}, not {port.type_name}"
                )
            found.setdefault(robot, []).append(kind)
            break
    return found
