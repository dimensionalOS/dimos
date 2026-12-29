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
from concurrent.futures import Future
import math
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time
from typing import Any, ClassVar, cast

from pydantic import PositiveInt
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import validate_cbor_entries
from dimos.sim2.description import (
    SceneConfig,
    compose_scene,
    scene_revision,
    when_scene_modules_started,
)
from dimos.sim2.devices import meeting
from dimos.sim2.pacing import Waker, WallClock
from dimos.sim2.physics.interface import (
    MountedBackend,
    PhysicsBackend,
    capture,
    entity_paths_of,
    named_action,
)
from dimos.sim2.protocols.devices import SimulatedRobotSpec
from dimos.sim2.publication import PublicationRate
from dimos.sim2.state import WORLD_ID, WORLD_PATH, changes_from, hashed_id, naming, random_clock_id
from dimos.utils.logging_config import setup_logger

logger = setup_logger()
WARNING_INTERVAL_S = 5.0


class SimConfig(SceneConfig):
    gravity_world: tuple[float, float, float] = (0.0, 0.0, -9.81)
    backend: Callable[[], PhysicsBackend]
    dt_ns: int = 2_000_000
    # Stamps on wall time, stepping to catch up to it (times speed); off runs its own clock from 0, as before.
    wall_time: bool = True
    # Sim seconds per wall second, on wall time: below 1 gives a slow machine headroom, above 1 runs a scenario faster.
    speed: float = 1.0
    # Most sim time one catch-up covers; past it the excess is dropped and stamps rebased, rather than spiralling.
    max_burst_seconds: float = 0.1
    # Wall seconds each real-time-factor measurement spans; longer smooths it, shorter reacts sooner.
    report_window_s: float = 1.0
    # Below this share of the target speed it warns; lower it on a machine known to run a little slow.
    slow_warning_factor: float = 0.9
    pace_to_wall_time: bool = True
    # How far ahead (sim seconds) a command may be scheduled or stay valid; raise it for a controller that plans further ahead.
    command_horizon_s: float = 10.0
    observation_hz: float = 500
    # The local observations stream stays complete, even for LATEST mailboxes.
    # This additional stream is opt-in for remote subscribers with WorldMirror.
    publish_changes: bool = False
    keyframe_interval: int = 100
    # Each controller reuses a stable source ID for the life of this run.
    max_command_sources: PositiveInt = 256
    joint_ids: tuple[str, ...] = ()
    object_contact_rates: dict[str, float] = {}


class SimModule(Module):
    """Advance fixed physics steps independently of command and sensor arrival.

    On wall time (the default) its stamps are wall time: a step's stamp is when it happened, and a world too slow
    to keep up drops time rather than falling behind.

    Due, unexpired actions apply before the next step. Joint targets persist
    until replaced or expired; expiry holds the current joint position.
    """

    config: SimConfig
    dedicated_worker: ClassVar[bool] = True
    ready_when_started: ClassVar[bool] = False
    actions: In[ActionCommand]
    observations: Out[WorldState]
    changes: Out[WorldState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._backend = self.config.backend()
        self._composed: Future[None] = Future()
        self._first_sample = threading.Event()
        self._threads: list[threading.Thread] = []
        self._clock_id = random_clock_id()
        # _sim_ns is sim time since start; the stamps (_time_ns) are a wall start plus it on wall time.
        self._epoch = self._time_ns = self._sim_ns = 0
        self._observations: Queue[WorldState] = Queue(4)
        self._published: WorldState | None = None
        self._ready: Future[None] = Future()
        self._commands: Queue[ActionCommand] = Queue(256)
        self._pending: list[ActionCommand] = []
        self._operations: Queue[tuple[str, tuple[Any, ...], Future[Any]]] = Queue(32)
        self._done = threading.Event()
        # Set by each operation and by stop(), so a faulted world sleeps until one arrives.
        self._wake = threading.Event()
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
            "epoch": 0,
            "accepted_commands": 0,
            "late_commands": 0,
            "expired_targets": 0,
            "dropped_observations": 0,
            "real_time_factor": 0.0,
        }
        self._sequences: dict[str, int] = {}
        self._expires: dict[str, int] = {}
        self._next_sample_ns = 0
        self._next_warning = 0.0
        self._publication_rate = PublicationRate(self, "observations", self.config.observation_hz)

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
        # A single stream multiplexes independent controllers. Queue every command
        # before returning to the transport, including bursts within one loop tick.
        self.register_disposable(Disposable(self.actions.subscribe(self.submit)))
        if self.config.scene is not None:
            self._scene = (
                UsdModel.from_file(self.config.scene)
                if isinstance(self.config.scene, Path)
                else self.config.scene
            )
            self._start_physics()
        else:
            when_scene_modules_started(self, self._begin_scene)

    def _begin_scene(self, modules: list[Any]) -> None:
        if self._done.is_set():
            return
        try:
            self._compose(modules)
            if not self._done.is_set():
                self._start_physics()
        except Exception as error:
            self._set_status(status="fault", error=repr(error))
            if not self._composed.done():
                self._composed.set_exception(error)
            if not self._ready.done():
                self._ready.set_exception(error)
            self._first_sample.set()
            # This callback runs after start() has returned, outside the normal
            # startup exception handler. Report the same lifecycle failure.
            self._events.publish("module_crashed", error=error)
            raise

    def _compose(self, modules: list[Any]) -> None:
        devices = [m.simulated_robot() for m in meeting(SimulatedRobotSpec, modules)]
        if devices or self.config.object_contact_rates:
            if not isinstance(self._backend, MountedBackend):
                raise ValueError("Selected physics backend does not provide mounted body control")
            if self.config.joint_ids:
                raise ValueError("Mounted devices require the complete joint set")
            self._backend.configure_mounts(devices, self.config.object_contact_rates)
        self._scene = compose_scene(modules, self.config)

    @rpc
    def get_world_usd(self) -> str:
        """The exact scene compiled for this run, available to independent renderers."""
        self._composed.result(timeout=60)
        return self._scene.usd

    def _start_physics(self) -> None:
        self._composed.set_result(None)
        self._threads = [threading.Thread(target=self._run, name="sim2-physics", daemon=True)]
        try:
            self._threads[0].start()
            self._ready.result(timeout=120)
            self._publication_rate.begin()
            publisher = threading.Thread(
                target=self._publish, name="sim2-observations", daemon=True
            )
            self._threads.append(publisher)
            publisher.start()
        except Exception:
            self._stop_physics()
            raise

    @rpc
    def submit(self, command: ActionCommand) -> None:
        self._commands.put_nowait(command)

    @rpc
    def inspect(self) -> WorldState:
        return cast("WorldState", self._request("inspect"))

    @rpc
    def snapshot(self) -> WorldState:
        """Latest published full acquisition, even when changes are coalesced or lost."""
        self._ready.result(timeout=120)
        self._first_sample.wait(timeout=5)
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
        self._stop_physics()
        super().stop()

    def _stop_physics(self) -> None:
        self._done.set()
        self._wake.set()
        for thread in self._threads:
            if thread.ident is None:
                continue
            thread.join(timeout=5)
            if thread.is_alive():
                raise RuntimeError(f"{thread.name} did not stop")

    def _load(self) -> None:
        c = self.config
        if c.keyframe_interval < 1:
            raise ValueError("keyframe interval must be positive")
        if not 0 < c.dt_ns <= 20_000_000:
            raise ValueError("physics dt must be in (0, 20 ms]")
        if not math.isfinite(c.observation_hz) or not 0 < c.observation_hz <= 1e9 / c.dt_ns:
            raise ValueError("truth rate must be positive and no faster than physics")
        if not math.isfinite(c.max_burst_seconds) or c.max_burst_seconds < 0:
            raise ValueError("max burst must be finite and not negative")
        self._horizon_ns = round(c.command_horizon_s * 1e9)
        self._wall = WallClock(c.dt_ns, round(c.max_burst_seconds * 1e9), c.speed)
        self._model_revision = scene_revision(self._scene)
        self._backend.load(self._scene, c.dt_ns, c.gravity_world)
        if not set(c.joint_ids) <= set(self._backend.joint_ids):
            raise ValueError("unknown exported joint")
        ids, _ = naming(entity_paths_of(self._backend))
        self._paths = {WORLD_ID: WORLD_PATH, **{entity: path for path, entity in ids.items()}}
        self._joint_paths = {ids[path]: path for path in self._backend.joint_ids}
        self._set_status(status="running")
        self._ready.set_result(None)

    def _header(self, source: str, frame: str = "") -> SampleHeader:
        return SampleHeader(
            clock_id=self._clock_id,
            epoch=self._epoch,
            time_ns=self._time_ns,
            source_id=hashed_id(source),
            sequence=self._time_ns // self.config.dt_ns,
            frame_id=frame,
        )

    def _inspect(self) -> WorldState:
        """Capture one complete acquisition on the physics owner thread."""
        return capture(
            self._backend,
            self._header("sim/observations", "world"),
            self._model_revision,
            self.config.joint_ids,
        )

    def _apply_commands(self) -> None:
        for _ in range(256 - len(self._pending)):
            try:
                self._pending.append(self._commands.get_nowait())
            except Empty:
                break
        pending, self._pending = self._pending, []
        for command in pending:
            try:
                h = command.header
                if h.clock_id != self._clock_id or h.epoch != self._epoch:
                    raise ValueError("wrong clock or stale epoch")
                if not h.source_id or h.time_ns < 0:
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
                    h.source_id not in self._sequences
                    and len(self._sequences) >= self.config.max_command_sources
                ):
                    raise ValueError("command source limit reached")
                if h.sequence <= self._sequences.get(h.source_id, -1):
                    raise ValueError("duplicate or out-of-order command")
                if command.apply_at_ns > self._time_ns:
                    if command.apply_at_ns - self._time_ns > self._horizon_ns:
                        raise ValueError("command scheduled too far ahead")
                    self._pending.append(command)
                    continue
                if not self._time_ns < command.valid_until_ns <= self._time_ns + self._horizon_ns:
                    raise ValueError("command validity must be within the command horizon")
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
                self._expires.update((n, command.valid_until_ns) for n in names)
                self._sequences[h.source_id] = h.sequence
                with self._status_lock:
                    self._status["accepted_commands"] += 1
                    self._status["late_commands"] += int(command.apply_at_ns < self._time_ns)
            except ValueError as error:
                with self._status_lock:
                    self._status["rejected_commands"] += 1
                    self._status["last_rejection"] = str(error)
                self._warn("Simulation command rejected", reason=str(error))

    def _step(self) -> None:
        expired = tuple(n for n, end in self._expires.items() if end <= self._time_ns)
        if expired:
            self._backend.hold(expired)
            for name in expired:
                del self._expires[name]
            with self._status_lock:
                self._status["expired_targets"] += len(expired)
            self._warn(
                "Simulation joint targets expired; holding current positions", joints=expired
            )
        self._backend.step()
        self._sim_ns += self.config.dt_ns
        self._time_ns += self.config.dt_ns
        with self._status_lock:
            self._status.update(time_ns=self._time_ns, sim_time_ns=self._sim_ns, epoch=self._epoch)

    def _set_status(self, **fields: Any) -> None:
        with self._status_lock:
            self._status.update(
                fields, time_ns=self._time_ns, sim_time_ns=self._sim_ns, epoch=self._epoch
            )

    def _sample_truth(self) -> None:
        if self._time_ns >= self._next_sample_ns:
            sample = self._inspect()
            try:
                self._observations.put_nowait(sample)
            except Full:
                # Publishing must not stall physics. Keep the newest acquisition.
                try:
                    self._observations.get_nowait()
                except Empty:
                    pass
                self._observations.put_nowait(sample)
                with self._status_lock:
                    self._status["dropped_observations"] += 1
                self._warn("Simulation publication is falling behind; dropping observations")
            period = round(1e9 / self.config.observation_hz)
            self._next_sample_ns = (self._time_ns // period + 1) * period

    def _warn(self, message: str, **fields: Any) -> None:
        now = time.monotonic()
        if now >= self._next_warning:
            logger.warning(message, **fields)
            self._next_warning = now + WARNING_INTERVAL_S

    def _run(self) -> None:
        waker = Waker(self._done)
        try:
            self._load()
            if self.config.wall_time:
                self._run_on_wall_time(waker)
            else:
                self._run_on_own_clock(waker)
        except Exception as error:
            # Thread boundary: preserve the error for RPC/status and unblock startup.
            self._set_status(status="fault", error=repr(error))
            if not self._ready.done():
                self._ready.set_exception(error)
        finally:
            self._done.set()
            waker.close()
            self._backend.close()

    def _rebase(self) -> None:
        self._wall.rebase(self._sim_ns)
        self._time_ns = self._wall.start_ns + self._sim_ns

    def _run_on_wall_time(self, waker: Waker) -> None:
        """Each pass catches the world up to wall time, at most a max burst of it, then sleeps to the next step."""
        self._rebase()
        report_at, report_sim_ns = time.monotonic(), self._sim_ns
        paused = False
        while not self._done.is_set():
            self._process_operations()
            if self.status()["status"] == "fault":
                paused = True
                self._wait_for_operation()
                continue
            if paused:
                # A world that waited stamps its frames on wall time again, counting no sim time for the wait.
                paused = False
                self._rebase()
            for _ in range(self._wall.steps_due(self._sim_ns)):
                self._apply_commands()
                self._sample_truth()
                self._step()
            if self._wall.stepped():
                self._time_ns = self._wall.start_ns + self._sim_ns
                with self._status_lock:
                    self._status["late_steps"] += 1
                    self._status["dropped_ns"] = self._wall.dropped_ns
                self._warn(
                    "Simulation fell behind wall time; dropped time and rebased its stamps",
                    dropped_ns=self._wall.dropped_ns,
                )
            report_at, report_sim_ns = self._report(report_at, report_sim_ns)
            waker.wait(self._wall.wait_s(self._sim_ns))

    def _run_on_own_clock(self, waker: Waker) -> None:
        """Fixed steps on a clock from 0, never dropping time; paced to wall time when pace_to_wall_time is set."""
        deadline = time.monotonic()
        report_at, report_sim_ns = deadline, self._sim_ns
        step_s = self.config.dt_ns / 1e9
        while not self._done.is_set():
            self._process_operations()
            if self.status()["status"] == "fault":
                self._wait_for_operation()
                continue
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

    def _report(self, report_at: float, report_sim_ns: int) -> tuple[float, int]:
        now = time.monotonic()
        if now - report_at < self.config.report_window_s:
            return report_at, report_sim_ns
        factor = (self._sim_ns - report_sim_ns) / 1e9 / (now - report_at)
        self._set_status(real_time_factor=factor)
        if factor < self.config.slow_warning_factor * (
            self.config.speed if self.config.wall_time else 1.0
        ):
            self._warn("Simulation is running below real time", real_time_factor=factor)
        return now, self._sim_ns

    def _request(self, operation: str, *args: Any) -> Any:
        self._ready.result(timeout=120)
        if self._done.is_set():
            raise RuntimeError("simulation stopped")
        future: Future[Any] = Future()
        self._operations.put_nowait((operation, args, future))
        self._wake.set()
        return future.result(timeout=5)

    def _wait_for_operation(self) -> None:
        # An operation that came after the last _process_operations set the event, so none is missed.
        self._wake.wait()
        self._wake.clear()

    def _process_operations(self) -> None:
        try:
            operation, args, future = self._operations.get_nowait()
        except Empty:
            return
        try:
            if operation == "place":
                self._backend.place(*args)
            elif operation != "inspect":
                raise ValueError("unknown simulation operation")
            future.set_result(self._inspect())
        except (ValueError, KeyError) as error:
            future.set_exception(error)

    def _publish(self) -> None:
        count = 0
        try:
            while not self._done.is_set():
                try:
                    sample = self._observations.get(timeout=0.05)
                except Empty:
                    continue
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
            self._publication_failed(error)

    def _publication_failed(self, error: Exception) -> None:
        with self._status_lock:
            self._status.update(status="fault", publication_error=repr(error))
        self._done.set()
        self._wake.set()
