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

"""DimOS simulation module: time, commands, stepping and physical truth."""

from collections.abc import Callable
from concurrent.futures import Future, InvalidStateError
import math
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time
from typing import Any, ClassVar, cast

from pydantic import NonNegativeFloat, PositiveFloat, PositiveInt
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import validate_cbor_entries
from dimos.sim2.constants import STANDARD_GRAVITY
from dimos.sim2.description import (
    SceneConfig,
    compose_scene,
    scene_revision,
    when_scene_modules_started,
)
from dimos.sim2.devices import SimulatedRobot, meeting
from dimos.sim2.pacing import Waker, WallClock
from dimos.sim2.physics.interface import (
    MountedBackend,
    PhysicsBackend,
    capture,
    named_action,
)
from dimos.sim2.protocols.devices import SimulatedRobotSpec
from dimos.sim2.publication import PublicationRate, PublicationRateConfig
from dimos.sim2.state import WORLD_ID, WORLD_PATH, changes_from, hashed_id, naming, random_clock_id
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.assets import resolve_usd_assets

logger = setup_logger()


class SimConfig(SceneConfig):
    # Change it for another planet, or to zero for a test free of gravity.
    gravity_world: tuple[float, float, float] = STANDARD_GRAVITY
    # The physics engine: MujocoBackend for articulated robots and contacts, DimSimBackend for fast planar bases.
    backend: Callable[[], PhysicsBackend]
    # The physics step; smaller is more accurate and stable but costs more per simulated second.
    dt_ns: PositiveInt = 2_000_000
    # Stamps on wall time, stepping to catch up to it (times speed); off, or with pace_to_wall_time off, runs its own clock from 0.
    wall_time: bool = True
    # Sim seconds per wall second on wall time (stamps then count sim time): below 1 gives a slow machine headroom, above 1 runs faster.
    speed: PositiveFloat = 1.0
    # Most sim time one catch-up covers; past it the excess is dropped and stamps rebased, rather than spiralling.
    max_burst_seconds: NonNegativeFloat = 0.1
    # Off, physics runs as fast as it can on its own clock instead of at the wall clock's pace (wall_time is then ignored).
    pace_to_wall_time: bool = True
    # How often the whole world's state is published; lower it to save bandwidth.
    observation_hz: float = 500
    # An opt-in diff stream for remote WorldMirror subscribers; observations stays complete.
    publish_changes: bool = False
    # Every this-many changes packets is a full one, so a late subscriber catches up; lower it for lossy links.
    keyframe_interval: PositiveInt = 100
    # Sources are never evicted (that would let an old source replay); raise it for more controllers.
    max_command_sources: PositiveInt = 256
    # Actions waiting for their time; raise it for controllers that queue far ahead.
    max_pending_commands: PositiveInt = 256
    # Actions arriving between two steps; more are rejected, so a flood cannot grow memory or starve physics.
    max_arriving_commands: PositiveInt = 1024
    # How far ahead an action may start or stay valid; raise it for slow planners.
    max_command_horizon_ns: PositiveInt = 10_000_000_000
    # Acquisitions held for a slow publisher before the oldest is dropped; more rides out longer stalls.
    observation_buffer: PositiveInt = 4
    # Seconds between repeats of one warning; lower it to see each one while debugging.
    warning_interval_s: PositiveFloat = 5.0
    # The wall-clock window of the real-time factor, and the factor below which it warns.
    real_time_window_s: PositiveFloat = 1.0
    min_real_time_factor: PositiveFloat = 0.9
    # When the observations output counts as too slow.
    publication: PublicationRateConfig = PublicationRateConfig()
    # Publish only these joints (by path) instead of all; for a scene without mounted robots.
    joint_ids: tuple[str, ...] = ()
    # Contact samples per second for scene objects, by name pattern; set it to measure what touches a prop.
    object_contact_rates: dict[str, float] = {}


def _settle(future: Future[Any], error: Exception) -> None:
    try:
        future.set_exception(error)
    except InvalidStateError:
        pass


class SimModule(Module):
    """Advance fixed physics steps independently of command and sensor arrival.

    Due, unexpired actions apply before the next step. Joint targets persist
    until replaced or expired; expiry returns each joint to its authored drive,
    which holds still (a position servo at the measured position, a velocity servo at zero).

    On wall time (the default) its stamps are wall time: a step's stamp is when it happened, and a world too slow
    to keep up drops time rather than falling behind.
    """

    config: SimConfig
    dedicated_worker: ClassVar[bool] = True
    ready_when_started: ClassVar[bool] = False
    actions: In[ActionCommand]
    observations: Out[WorldState]
    changes: Out[WorldState]
    # How many times this run's world has started over: 0 at start, one more on each reset.
    epoch: Out[Int32]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._backend = self.config.backend()
        self._composed: Future[None] = Future()
        self._first_sample = threading.Event()
        self._physics: threading.Thread | None = None
        self._waker: Waker | None = None
        self._publisher: threading.Thread | None = None
        self._clock_id = random_clock_id()
        # _sim_ns is sim time since start; the stamps (_time_ns) are a wall start plus it on wall time.
        self._time_ns = self._sim_ns = 0
        self._epoch = 0
        self._observations: Queue[WorldState | None] = Queue(self.config.observation_buffer)
        self._published: WorldState | None = None
        self._ready: Future[None] = Future()
        self._commands: Queue[ActionCommand] = Queue(self.config.max_arriving_commands)
        self._pending: list[ActionCommand] = []
        self._operations: Queue[tuple[str, tuple[Any, ...], Future[Any]]] = Queue()
        self._operations_lock = threading.Lock()
        self._done = threading.Event()
        self._starting = False
        self._status_lock = threading.Lock()
        self._status: dict[str, Any] = {
            "status": "starting",
            "error": "",
            "publication_error": "",
            "rejected_commands": 0,
            "late_steps": 0,
            "time_ns": 0,
            "sim_time_ns": 0,
            "dropped_ns": 0,
            "accepted_commands": 0,
            "late_commands": 0,
            "expired_targets": 0,
            "dropped_observations": 0,
            "real_time_factor": 0.0,
        }
        self._sequences: dict[str, int] = {}
        self._expires: dict[str, int] = {}
        self._next_sample_ns = 0
        self._next_warning: dict[str, float] = {}
        # On wall time, sim time runs at speed times the wall clock, and so does the expected publication rate.
        self._publication_rate = PublicationRate(
            self,
            "observations",
            self.config.observation_hz * (self.config.speed if self._on_wall_time else 1.0),
            self.config.publication,
        )

    @rpc
    def simulation_config(self) -> dict[str, Any]:
        """Read this run's identity and gravity; available before physics starts."""
        return {
            "sim_clock_id": self._clock_id,
            "sim_gravity_world": self.config.gravity_world,
        }

    @rpc
    def start(self) -> None:
        super().start()
        # Queue every command before returning to the transport: one stream carries many controllers.
        self.register_disposable(Disposable(self.actions.subscribe(self.submit)))
        self._starting = True
        try:
            if self.config.scene is not None:
                scene = self.config.scene
                self._scene = UsdModel.from_file(scene) if isinstance(scene, Path) else scene
                self._configure_backend([])
                self._start_physics()
            else:
                when_scene_modules_started(self, self._begin_scene, self._fail_startup)
                # A provider that crashed before start() returned fails it at once.
                if self._ready.done() and (failed := self._ready.exception()) is not None:
                    raise failed
        except Exception as error:
            self._fail_startup(error)
            raise
        finally:
            self._starting = False

    def _begin_scene(self, modules: list[Any]) -> None:
        if self._done.is_set():
            return
        try:
            self._configure_backend(
                [module.simulated_robot() for module in meeting(SimulatedRobotSpec, modules)]
            )
            self._scene = compose_scene(modules, self.config)
            if not self._done.is_set():
                self._start_physics()
        except Exception as error:
            self._fail_startup(error)
            raise

    def _fail_startup(self, error: Exception) -> None:
        self._set_status(status="fault", error=repr(error))
        _settle(self._composed, error)
        _settle(self._ready, error)
        self._first_sample.set()
        # start() reports its own failure; a deferred start has already returned.
        if not self._starting:
            self._events.publish("module_crashed", error=error)

    def _configure_backend(self, devices: list[SimulatedRobot]) -> None:
        if not devices and not self.config.object_contact_rates:
            return
        if not isinstance(self._backend, MountedBackend):
            raise ValueError("Selected physics backend does not provide mounted body control")
        if devices and self.config.joint_ids:
            raise ValueError("Mounted devices require the complete joint set")
        self._backend.configure_mounts(devices, self.config.object_contact_rates)

    @rpc
    def get_world_usd(self) -> str:
        """The exact scene compiled for this run, with its asset paths absolute, for independent renderers."""
        self._composed.result()
        source = self._scene.source_path
        if source is None:
            return self._scene.usd
        return resolve_usd_assets(self._scene.usd, str(source.resolve().parent))

    @property
    def _on_wall_time(self) -> bool:
        return self.config.wall_time and self.config.pace_to_wall_time

    def _start_physics(self) -> None:
        self._composed.set_result(None)
        self._waker = Waker()
        self._physics = threading.Thread(target=self._run, name="sim2-physics", daemon=True)
        try:
            self._physics.start()
            self._ready.result()
            self.epoch.publish(Int32(self._epoch))
            self._publication_rate.begin()
            self._publisher = threading.Thread(
                target=self._publish, name="sim2-observations", daemon=True
            )
            self._publisher.start()
        except Exception:
            self._stop_physics()
            if self._physics.ident is None:
                # The thread that closes the waker never ran.
                self._waker.close()
            raise

    @rpc
    def submit(self, command: ActionCommand) -> None:
        try:
            self._commands.put_nowait(command)
        except Full:
            with self._status_lock:
                self._status["rejected_commands"] += 1
                self._status["last_rejection"] = "too many commands arriving at once"
            self._warn("Simulation command rejected", reason="too many commands arriving at once")

    @rpc
    def inspect(self) -> WorldState:
        return cast("WorldState", self._request("inspect"))

    @rpc
    def snapshot(self) -> WorldState:
        """Latest published full acquisition, even when changes are coalesced or lost."""
        self._ready.result()
        self._first_sample.wait()
        sample = self._published
        if sample is None:
            raise RuntimeError("no published simulation observation yet")
        return sample

    @rpc
    def place(self, body_id: str, pose: tuple[float, ...]) -> WorldState:
        return cast("WorldState", self._request("place", body_id, pose))

    @rpc
    def status(self) -> dict[str, Any]:
        with self._status_lock:
            return dict(self._status)

    @rpc
    def stop(self) -> None:
        try:
            self._stop_physics()
        finally:
            # Closing the transports also frees a publisher blocked on one.
            super().stop()
            if self._publisher is not None and self._publisher.ident is not None:
                self._publisher.join()

    def _stop_physics(self) -> None:
        self._done.set()
        stopped = RuntimeError("simulation stopped")
        _settle(self._composed, stopped)
        _settle(self._ready, stopped)
        self._first_sample.set()
        if self._waker is not None:
            self._waker.wake()
        self._backend.interrupt()
        if self._physics is not None and self._physics.ident is not None:
            self._physics.join()

    def _load(self) -> None:
        config = self.config
        if not math.isfinite(config.observation_hz) or not (
            0 < config.observation_hz <= 1e9 / config.dt_ns
        ):
            raise ValueError("truth rate must be positive and no faster than physics")
        self._wall = WallClock(config.dt_ns, round(config.max_burst_seconds * 1e9), config.speed)
        self._model_revision = scene_revision(self._scene)
        self._backend.load(self._scene, config.dt_ns, config.gravity_world)
        if not set(config.joint_ids) <= set(self._backend.joint_ids):
            raise ValueError("unknown exported joint")
        ids, _ = naming((*self._backend.body_ids, *self._backend.joint_ids))
        self._paths = {WORLD_ID: WORLD_PATH, **{entity: path for path, entity in ids.items()}}
        self._joint_paths = {ids[path]: path for path in self._backend.joint_ids}
        self._set_status(status="running")
        self._ready.set_result(None)

    def _inspect(self) -> WorldState:
        """Capture one complete acquisition on the physics owner thread."""
        header = SampleHeader(
            clock_id=self._clock_id,
            time_ns=self._time_ns,
            source_id=hashed_id("sim/observations"),
            sequence=self._time_ns // self.config.dt_ns,
            frame_id=WORLD_PATH,
        )
        return capture(self._backend, header, self._model_revision, self.config.joint_ids)

    def _apply_commands(self) -> None:
        while True:
            try:
                self._pending.append(self._commands.get_nowait())
            except Empty:
                break
        pending, self._pending = self._pending, []
        horizon = self.config.max_command_horizon_ns
        for command in pending:
            try:
                header = command.header
                if header.clock_id != self._clock_id:
                    raise ValueError("wrong clock")
                if not header.source_id or header.time_ns < 0:
                    raise ValueError("invalid action source or timestamp")
                if (
                    not 0
                    <= command.based_on_time_ns
                    <= command.apply_at_ns
                    < command.valid_until_ns
                ):
                    raise ValueError("invalid action schedule")
                # Evicting a source would allow replay of its earlier sequences.
                if (
                    header.source_id not in self._sequences
                    and len(self._sequences) >= self.config.max_command_sources
                ):
                    raise ValueError("command source limit reached")
                if header.sequence <= self._sequences.get(header.source_id, -1):
                    raise ValueError("duplicate or out-of-order command")
                if command.apply_at_ns > self._time_ns:
                    if command.apply_at_ns - self._time_ns > horizon:
                        raise ValueError("command scheduled too far ahead")
                    if len(self._pending) >= self.config.max_pending_commands:
                        raise ValueError("too many commands waiting for their time")
                    self._pending.append(command)
                    continue
                if not self._time_ns < command.valid_until_ns <= self._time_ns + horizon:
                    raise ValueError("command validity must end within the command horizon")
                if command.joint_commands_length != len(command.joint_commands):
                    raise ValueError("invalid joint target count")
                if command.cbor_commands_length != len(command.cbor_commands):
                    raise ValueError("invalid CBOR command count")
                if not command.joint_commands and not command.cbor_commands:
                    raise ValueError("empty action")
                validate_cbor_entries(command.cbor_commands, set(self._paths))
                joint_commands, cbor_commands = named_action(
                    command, self._paths, self._joint_paths
                )
                names = {name for row in joint_commands for name in row.joint_names}
                # Backend validates the whole action before changing any native state.
                self._backend.apply_action(joint_commands, cbor_commands)
                self._expires.update((name, command.valid_until_ns) for name in names)
                self._sequences[header.source_id] = header.sequence
                with self._status_lock:
                    self._status["accepted_commands"] += 1
                    self._status["late_commands"] += int(command.apply_at_ns < self._time_ns)
            except ValueError as error:
                with self._status_lock:
                    self._status["rejected_commands"] += 1
                    self._status["last_rejection"] = str(error)
                self._warn("Simulation command rejected", reason=str(error))

    def _step(self) -> None:
        expired = tuple(name for name, end in self._expires.items() if end <= self._time_ns)
        if expired:
            self._backend.hold(expired)
            for name in expired:
                del self._expires[name]
            with self._status_lock:
                self._status["expired_targets"] += len(expired)
            self._warn("Simulation joint targets expired; holding still", joints=expired)
        self._backend.step()
        self._sim_ns += self.config.dt_ns
        self._time_ns += self.config.dt_ns
        with self._status_lock:
            self._status.update(time_ns=self._time_ns, sim_time_ns=self._sim_ns)

    def _set_status(self, **fields: Any) -> None:
        with self._status_lock:
            self._status.update(fields, time_ns=self._time_ns, sim_time_ns=self._sim_ns)

    def _sample_truth(self) -> None:
        if self._time_ns < self._next_sample_ns:
            return
        sample = self._inspect()
        try:
            self._observations.put_nowait(sample)
        except Full:
            # Publishing must not stall physics. Keep the newest acquisition.
            self._make_room()
            self._observations.put_nowait(sample)
            with self._status_lock:
                self._status["dropped_observations"] += 1
            self._warn("Simulation publication is falling behind; dropping observations")
        period = round(1e9 / self.config.observation_hz)
        self._next_sample_ns = (self._time_ns // period + 1) * period

    def _make_room(self) -> None:
        try:
            self._observations.get_nowait()
        except Empty:
            pass

    def _warn(self, message: str, **fields: Any) -> None:
        now = time.monotonic()
        if now >= self._next_warning.get(message, 0.0):
            logger.warning(message, **fields)
            self._next_warning[message] = now + self.config.warning_interval_s

    def _run(self) -> None:
        waker = cast("Waker", self._waker)
        try:
            self._load()
            if self._on_wall_time:
                self._run_on_wall_time(waker)
            else:
                self._run_on_own_clock(waker)
        except Exception as error:
            # Thread boundary: preserve the error for RPC/status and unblock startup.
            self._set_status(status="fault", error=repr(error))
            _settle(self._ready, error)
        finally:
            with self._operations_lock:
                self._done.set()
            stopped = RuntimeError("simulation stopped")
            while True:
                try:
                    _settle(self._operations.get_nowait()[2], stopped)
                except Empty:
                    break
            # Wake the publisher so it sees the stop.
            self._make_room()
            self._observations.put_nowait(None)
            waker.close()
            self._backend.close()

    def _run_on_wall_time(self, waker: Waker) -> None:
        """Each pass catches the world up to wall time, at most a max burst of it, then sleeps to the next step."""
        self._wall.rebase(self._sim_ns)
        self._time_ns = self._wall.start_ns + self._sim_ns
        self._set_status()
        # The start state is the first acquisition, so readiness never waits a (slow-speed) step for it.
        self._sample_truth()
        report_at, report_sim_ns = time.monotonic(), self._sim_ns
        while not self._done.is_set():
            self._process_operations()
            steps = self._wall.steps_due(self._sim_ns)
            if self._wall.rebased():
                # Before the burst, so commands that expired in the dropped time stay expired.
                self._time_ns = self._wall.start_ns + self._sim_ns
                # The burst's first step is sampled, then the rebased stamps' boundaries, so rebases never starve observers.
                self._next_sample_ns = self._time_ns
                with self._status_lock:
                    self._status["late_steps"] += 1
                self._set_status(dropped_ns=self._wall.dropped_ns)
                self._warn(
                    "Simulation fell behind wall time; dropped time and rebased its stamps",
                    dropped_ns=self._wall.dropped_ns,
                )
            for _ in range(steps):
                if self._done.is_set():
                    break
                self._apply_commands()
                self._step()
                # After the step, so a step's state is published before the loop sleeps to the next one.
                self._sample_truth()
                # Requests are served between steps, not after a whole burst.
                self._process_operations()
            if steps:
                # Only just after stepping is the world on schedule; a request's wake between steps would read as slow.
                report_at, report_sim_ns = self._report(report_at, report_sim_ns)
            waker.wait(self._wall.wait_s(self._sim_ns))

    def _run_on_own_clock(self, waker: Waker) -> None:
        """Fixed steps on a clock from 0, never dropping time; paced to wall time when pace_to_wall_time is set."""
        deadline = time.monotonic()
        report_at, report_sim_ns = deadline, self._sim_ns
        step_s = self.config.dt_ns / 1e9
        while not self._done.is_set():
            self._process_operations()
            self._apply_commands()
            self._sample_truth()
            self._step()
            report_at, report_sim_ns = self._report(report_at, report_sim_ns)
            if self.config.pace_to_wall_time:
                deadline += step_s
                delay = deadline - time.monotonic()
                if delay < -step_s:
                    with self._status_lock:
                        self._status["late_steps"] += 1
                    deadline = time.monotonic()
                waker.wait(delay)
                # A request ends the wait early: serve it, then sleep out the rest of the step.
                while not self._done.is_set():
                    self._process_operations()
                    # Measured after serving, so the time a request took is not slept again.
                    if (delay := deadline - time.monotonic()) <= 0:
                        break
                    waker.wait(delay)

    def _report(self, report_at: float, report_sim_ns: int) -> tuple[float, int]:
        now = time.monotonic()
        if now - report_at < self.config.real_time_window_s:
            return report_at, report_sim_ns
        factor = (self._sim_ns - report_sim_ns) / 1e9 / (now - report_at)
        self._set_status(real_time_factor=factor)
        target = self.config.speed if self._on_wall_time else 1.0
        if factor < self.config.min_real_time_factor * target:
            self._warn("Simulation is running below real time", real_time_factor=factor)
        return now, self._sim_ns

    def _request(self, operation: str, *args: Any) -> Any:
        self._ready.result()
        future: Future[Any] = Future()
        with self._operations_lock:
            if self._done.is_set():
                raise RuntimeError("simulation stopped")
            self._operations.put_nowait((operation, args, future))
        # Ends a pacing sleep, so a slow speed never holds a request back for a step.
        cast("Waker", self._waker).wake()
        return future.result()

    def _process_operations(self) -> None:
        while True:
            try:
                operation, args, future = self._operations.get_nowait()
            except Empty:
                return
            try:
                if operation == "place":
                    self._backend.place(*args)
                future.set_result(self._inspect())
            except Exception as error:
                # A rejected request leaves physics running; any other error stops it, before the caller hears.
                stops = not isinstance(error, (ValueError, KeyError))
                if stops:
                    self._set_status(status="fault", error=repr(error))
                future.set_exception(error)
                if stops:
                    raise

    def _publish(self) -> None:
        count = 0
        try:
            while (sample := self._observations.get()) is not None:
                previous = self._published
                self._published = sample
                if previous is None:
                    self._first_sample.set()
                    self.announce_ready()
                self.observations.publish(sample)
                if self.config.publish_changes:
                    # Only diff after dequeue. A dropped acquisition must never be the base.
                    base = previous if count % self.config.keyframe_interval else None
                    self.changes.publish(changes_from(base, sample))
                    count += 1
                self._publication_rate.published()
        except Exception as error:
            with self._status_lock:
                self._status.update(status="fault", publication_error=repr(error))
            self._done.set()
            cast("Waker", self._waker).wake()
        finally:
            self._first_sample.set()
