# Copyright 2026-2027 Dimensional Inc.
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

from itertools import dropwhile, pairwise
import math
from pathlib import Path
from queue import Queue
import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock
import zlib

import cbor2
import pytest

from dimos.core.module import Module
from dimos.core.module_events import ModuleEvent, ModuleEventPublisher
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.constants import NS_PER_SECOND, PATH, WORLD_ID
from dimos.sim2.modules.sim import SimConfig, SimModule
from dimos.sim2.pacing import Waker, WallClock
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.state import (
    POSITION,
    body_ids,
    body_names,
    body_rows,
    joint_names,
    joint_rows,
    measured_ns,
    unix_time,
)

SLIDE = "world/world/left_mount/cartesian_pusher/joints/slide_x"


@pytest.fixture
def ticks() -> Queue[WorldState]:
    """Every observation the test's simulations publish."""
    return Queue()


@pytest.fixture
def make_sim(make_sim, ticks):
    def deploy(**settings):
        settings.setdefault("on_observations", ticks.put)
        # Fixed steps: on wall time a slow machine drops sim time that a command's sim-time effect counts on.
        settings.setdefault("wall_time", False)
        return make_sim(**settings)

    return deploy


@pytest.fixture
def until(ticks):
    def wait(predicate) -> None:
        """Re-check ``predicate`` after each published observation; pytest's own timeout ends a hang."""
        while not predicate():
            ticks.get()
            while not ticks.empty():
                ticks.get_nowait()

    return wait


@pytest.fixture
def after(ticks):
    def wait(sample: WorldState, steps: int) -> WorldState:
        """The first published observation at least ``steps`` physics steps after ``sample``."""
        while (state := ticks.get()).sequence < sample.sequence + steps:
            pass
        return state

    return wait


@pytest.fixture
def started(mujoco_usd, world, mocker, command_horizon_ns):
    """Start SimModules in this process, outside a blueprint, with their streams replaced by mocks."""
    mocker.patch.object(Module, "start")
    made: list[SimModule] = []

    def start(backend_type=MujocoBackend, **settings) -> SimModule:
        settings.setdefault("max_command_horizon_ns", command_horizon_ns)
        module = SimModule(backend=backend_type, **{"scene": world, **settings})
        for stream in ("actions", "observations", "changes", "epoch"):
            mocker.patch.object(module, stream)
        made.append(module)
        module.start()
        return module

    yield start
    for module in made:
        module.stop()


@pytest.fixture
def crashes(mocker):
    """Every module_crashed event announced, and an event set at the first."""
    crashed = threading.Event()
    announced: list[BaseException | None] = []

    def publish(_publisher, event, *, error=None, **_) -> None:
        if event == "module_crashed":
            announced.append(error)
            crashed.set()

    mocker.patch.object(ModuleEventPublisher, "publish", autospec=True, side_effect=publish)
    return SimpleNamespace(event=crashed, announced=announced)


def slide(state: WorldState, *, velocity: bool = False) -> float:
    """The left pusher's slide position (or velocity) in ``state``."""
    return float(joint_rows(state)[joint_names(state).index(SLIDE), 1 if velocity else 0])


def position(state: WorldState, body: str) -> list[float]:
    """The xyz position of ``body`` in ``state``."""
    return body_rows(state)[body_names(state).index(body), POSITION].tolist()


def extensions(state: WorldState) -> list[CborObservation]:
    """``state``'s properties other than its entities' paths."""
    return [prop for prop in state.cbor_observations if prop.key != PATH]


def handled(sim, count: int):
    """Whether ``count`` commands have been accepted or rejected, for ``until``."""
    return lambda: sim.status()["accepted_commands"] + sim.status()["rejected_commands"] >= count


def test_physics_advances_without_any_controller(make_sim, until):
    sim = make_sim()
    start = sim.status()["sim_time_ns"]
    until(lambda: sim.status()["sim_time_ns"] >= start + 100_000_000)
    assert sim.status()["status"] == "running"
    assert sim.status()["accepted_commands"] == 0


def test_independent_controllers_in_one_burst_reach_physics(make_sim, until, command):
    sim = make_sim()
    observation = sim.inspect()
    for name in joint_names(observation):
        if name.endswith("/slide_x"):
            action = command(observation, names=(name,))
            action.source_id = zlib.crc32(name.encode())
            sim.submit(action)
    until(handled(sim, 2))
    assert sim.status()["accepted_commands"] == 2
    assert sim.status()["rejected_commands"] == 0


def test_delayed_valid_action_applies_without_rewinding_or_waiting(make_sim, until, after, command):
    sim = make_sim(joint_ids=(SLIDE,))
    sample = sim.inspect()
    after(sample, 50)
    sim.submit(command(sample, positions=(0.3,)))
    until(handled(sim, 1))
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["late_commands"] == 1
    until(lambda: slide(sim.inspect()) > 0.1)


def test_nondivisible_export_rate_has_no_rounding_drift(make_sim, ticks):
    make_sim(observation_hz=200)
    steps = [ticks.get().sequence for _ in range(20)]
    assert all(b > a for a, b in pairwise(steps))
    # Each sample is the first 2 ms step at or after a 5 ms mark, however many the publisher dropped.
    assert all(step * 2 % 5 in (0, 1) for step in steps)


def test_source_limit_preserves_existing_controllers_and_replay_protection(
    make_sim, until, command
):
    sim = make_sim(max_command_sources=1)
    first = command(sim.inspect())
    sim.submit(first)
    until(handled(sim, 1))
    assert sim.status()["accepted_commands"] == 1
    second = command(sim.inspect())
    second.source_id = zlib.crc32(b"another-controller")
    sim.submit(second)
    sim.submit(first)
    sim.submit(command(sim.inspect()))
    until(handled(sim, 4))
    assert sim.status()["rejected_commands"] == 2
    assert sim.status()["accepted_commands"] == 2


def test_duplicate_commands_are_rejected(make_sim, until, command):
    sim = make_sim()
    good = command(sim.inspect())
    sim.submit(good)
    sim.submit(good)
    until(handled(sim, 2))
    assert sim.status()["rejected_commands"] == 1
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["error"] == ""


def test_future_action_waits_for_its_time_without_stalling_physics(make_sim, until, ticks, command):
    sim = make_sim(joint_ids=(SLIDE,))
    action = command(sim.inspect(), positions=(0.3,))
    action.apply_at_ns += 500_000_000
    sim.submit(action)
    # Physics keeps publishing while the action waits, and nothing moves before its time.
    while measured_ns(state := ticks.get()) < action.apply_at_ns:
        assert slide(state) == pytest.approx(0)
    until(handled(sim, 1))
    assert sim.status()["accepted_commands"] == 1
    until(lambda: slide(sim.inspect()) > 0.1)


def test_command_expiry_holds_motor_while_physics_continues(
    started, ticks, until, after, command, mocker
):
    # A wall clock that only physics steps move, so the 0.1 s lifetime spans exactly its 50 steps on any machine.
    clock = SimpleNamespace(now_ns=time.time_ns())

    class Backend(MujocoBackend):
        def step(self) -> None:
            super().step()
            clock.now_ns += SimConfig.model_fields["dt_ns"].default

    mocker.patch(
        "dimos.sim2.modules.sim.time",
        SimpleNamespace(time_ns=lambda: clock.now_ns, monotonic=time.monotonic),
    )
    # In this process, so the patched clock is the one the sim reads.
    sim = started(Backend, joint_ids=(SLIDE,))
    sim.observations.publish.side_effect = ticks.put
    # A creep takes over a minute to reach the slide's end, so its expiry lands mid-travel.
    creep = dict(positions=(0.0,), velocities=[0.01], kp=0.0, kd=20.0)
    sim.submit(command(sim.inspect(), **creep))
    until(lambda: slide(sim.inspect()) > 0.001)
    sim.submit(command(sim.inspect(), ttl=0.1, **creep))
    until(lambda: sim.status()["expired_targets"] == 1)
    # Holding changes the target, not the velocity, so check a settled hold one simulated second later.
    state = after(sim.inspect(), 500)
    assert 0.001 < slide(state) < 0.5
    assert abs(slide(state, velocity=True)) < 0.05
    held = after(state, 100)
    assert joint_rows(held)[:, 0] == pytest.approx(joint_rows(state)[:, 0], abs=0.005)
    assert abs(slide(held, velocity=True)) < 0.05


def test_place_is_atomic_and_does_not_restart_time(make_sim):
    sim = make_sim()
    before = sim.inspect()
    with pytest.raises(ValueError, match="free root"):
        sim.place(
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool",
            (0.2, 0.2, 0.4, 0, 0, 0, 1),
        )
    placed = sim.place("world/world/box_mount/box/box", (0.2, 0.2, 0.4, 0, 0, 0, 1))
    assert position(placed, "world/world/box_mount/box/box") == pytest.approx((0.2, 0.2, 0.4))
    assert measured_ns(placed) >= measured_ns(before)


def test_a_very_slow_world_answers_requests_without_waiting_for_a_step(make_sim):
    # A step comes due every ~23 days, so every answer here comes from a wake, never from a step.
    sim = make_sim(wall_time=True, speed=1e-9)
    start = sim.snapshot()
    placed = sim.place("world/world/box_mount/box/box", (0.2, 0.2, 0.4, 0, 0, 0, 1))
    assert placed.sequence == start.sequence
    assert sim.inspect().sequence == start.sequence
    # The fixture's teardown stops it, which a sleeping wall-time loop must also wake for.


def test_a_request_never_makes_a_paced_world_step_early(make_sim):
    # A step every ~12 days on its own paced clock: a request may wake the loop but never takes a step.
    sim = make_sim(dt_ns=10**15, observation_hz=1e-7)
    start = sim.inspect().sequence
    for _ in range(5):
        assert sim.inspect().sequence == start


def started_on_virtual_time(world, mocker, now_ns, read_wall_clock=None, **settings):
    """A SimModule run in this process on a clock that moves only when the test moves ``now_ns[0]``; every published stamp goes on its queue."""
    clock = mocker.patch("dimos.sim2.modules.sim.time")
    clock.monotonic.side_effect = lambda: now_ns[0] / NS_PER_SECOND
    clock.time_ns.side_effect = read_wall_clock or (lambda: now_ns[0])
    mocker.patch(
        "dimos.sim2.modules.sim.WallClock",
        lambda dt_ns, max_burst_ns, speed: WallClock(dt_ns, max_burst_ns, speed, lambda: now_ns[0]),
    )
    mocker.patch.object(Module, "start")
    sim = SimModule(scene=world, backend=MujocoBackend, **settings)
    mocker.patch.object(sim, "actions")
    mocker.patch.object(sim, "epoch")
    published: Queue[int] = Queue()
    observations = mocker.patch.object(sim, "observations")
    observations.publish.side_effect = lambda state: published.put(measured_ns(state))
    return sim, published


def run_on_virtual_wall_time(
    world, mocker, advance, passes=12, each_step_published=True, **settings
):
    """Run the wall-time loop for ``passes`` sleeps on a virtual clock that each sleep moves by ``advance(seconds)``; per sleep, the status, and every published stamp."""
    now_ns = [5_000_000_000]
    sim, published = started_on_virtual_time(world, mocker, now_ns, **settings)
    sleep = Waker.wait
    parked = threading.Event()
    statuses: list[dict] = []
    newest = [0]

    def wait(waker, seconds):
        status = sim.status()
        if each_step_published:
            # Blocks until the last step's state is published; one never published hangs until pytest's timeout.
            while newest[0] < status["time_ns"]:
                newest[0] = published.get()
        statuses.append(status)
        if len(statuses) >= passes:
            parked.set()
            sleep(waker, math.inf)
            return
        now_ns[0] += round(advance(seconds) * NS_PER_SECOND)

    mocker.patch.object(Waker, "wait", wait)
    try:
        sim.start()
        parked.wait()
        assert sim.status()["error"] == ""
        return sim, statuses, published
    finally:
        sim.stop()


def test_a_step_is_published_before_the_loop_sleeps_to_the_next(mujoco_usd, world, mocker):
    # Each sleep is a whole slow step long, so a state left unpublished would wait that long.
    _, statuses, _ = run_on_virtual_wall_time(world, mocker, lambda seconds: seconds, speed=0.001)
    assert len(statuses) == 12


def test_dropping_time_every_pass_still_publishes_every_burst(mujoco_usd, world, mocker):
    # Every sleep overshoots by 3 steps with a 1-step burst, so every pass drops time.
    _, statuses, _ = run_on_virtual_wall_time(
        world, mocker, lambda seconds: seconds + 0.006, observation_hz=200, max_burst_seconds=0
    )
    assert statuses[-1]["dropped_ns"] > 0


def test_dropping_time_every_pass_publishes_no_faster_than_observation_hz(
    mujoco_usd, world, mocker
):
    # Every pass drops time, and each pass is far shorter than a 10 Hz observation period.
    sim, statuses, published = run_on_virtual_wall_time(
        world,
        mocker,
        lambda seconds: seconds + 0.006,
        passes=60,
        each_step_published=False,
        observation_hz=10,
        max_burst_seconds=0,
    )
    assert statuses[-1]["dropped_ns"] > 0
    stamps = {published.get(), published.get()}
    while not published.empty():
        stamps.add(published.get_nowait())
    elapsed_s = (statuses[-1]["time_ns"] - statuses[0]["time_ns"]) / NS_PER_SECOND
    # An acquisition the publisher could not keep up with is dropped, but was still taken.
    taken = len(stamps) + statuses[-1]["dropped_observations"]
    assert taken <= elapsed_s * sim.config.observation_hz + 1


def test_a_request_wake_between_steps_does_not_read_as_running_slow(mujoco_usd, world, mocker):
    # Every other sleep ends halfway, as a request's wake does: the world is then half a step behind its schedule.
    halves = iter([1, 0.5] * 50)
    sim, statuses, _ = run_on_virtual_wall_time(
        world,
        mocker,
        lambda seconds: seconds * next(halves),
        passes=40,
        dt_ns=100_000_000,
        observation_hz=10,
        real_time_window_s=0.05,
    )
    factors = list(dropwhile(lambda factor: factor == 0, (s["real_time_factor"] for s in statuses)))
    assert factors
    assert min(factors) >= sim.config.min_real_time_factor


def test_time_spent_serving_a_request_is_not_slept_again(mujoco_usd, world, mocker):
    # A virtual clock: a request arrives 20 ms into a 100 ms step and takes 30 ms to serve.
    now_ns = [0]
    serving_cost_ns = [0]

    def read_wall_clock():
        # Serving a request reads the clock to stamp its answer: the request's cost passes there.
        now_ns[0] += serving_cost_ns[0]
        serving_cost_ns[0] = 0
        return now_ns[0]

    sim, _ = started_on_virtual_time(
        world,
        mocker,
        now_ns,
        read_wall_clock,
        wall_time=False,
        dt_ns=100_000_000,
        observation_hz=10,
    )
    sleep = Waker.wait
    asleep = threading.Event()
    parked = threading.Event()
    waits = []

    def wait(waker, seconds):
        waits.append(seconds)
        if len(waits) == 1:
            now_ns[0] += 20_000_000
            asleep.set()
            sleep(waker, math.inf)
        else:
            parked.set()
            sleep(waker, math.inf)

    mocker.patch.object(Waker, "wait", wait)
    try:
        sim.start()
        asleep.wait()
        serving_cost_ns[0] = 30_000_000
        sim.inspect()
        parked.wait()
    finally:
        sim.stop()
    assert waits == pytest.approx([0.1, 0.05])


def test_pacing_off_never_drops_time_and_still_stamps_the_wall_clock(make_sim, until):
    started_ns = time.time_ns()
    sim = make_sim(wall_time=True, pace_to_wall_time=False)
    until(lambda: sim.status()["sim_time_ns"] > 0)
    status = sim.status()
    assert started_ns <= status["time_ns"] <= time.time_ns()
    assert status["dropped_ns"] == 0


def test_placement_reaches_observers_without_a_controller(make_sim) -> None:
    samples: Queue[WorldState] = Queue()
    sim = make_sim(on_observations=samples.put, observation_hz=50)
    box = "world/world/box_mount/box/box"
    before = samples.get()
    assert position(before, box)[0] != pytest.approx(0.2)
    placed = sim.place(box, (0.2, 0.2, 0.4, 0, 0, 0, 1))
    # Skip samples still in transit from before the placement.
    after = samples.get()
    while after.sequence <= placed.sequence:
        after = samples.get()
    assert measured_ns(after) > measured_ns(placed)
    assert position(after, box)[:2] == pytest.approx((0.2, 0.2))
    assert sim.status()["accepted_commands"] == 0


class ExtendedMujocoBackend(MujocoBackend):
    """Optional truth disappears when the pusher leaves its starting position."""

    def read_cbor_observations(self, wall_ns: int):
        if (
            self.data.qpos[
                self.model.joint("world/world/left_mount/cartesian_pusher/joints/slide_x").qposadr[
                    0
                ]
            ]
            > 0.01
        ):
            return []
        value = cbor2.dumps({"temperature_c": 21.5})
        return [NamedCbor("world/world/box_mount/box/box", "thermal", value)]


def test_complete_state_replaces_extensions_and_keeps_one_acquisition(make_sim, until, command):
    sim = make_sim(backend_type=ExtendedMujocoBackend)
    first = sim.inspect()
    assert cbor2.loads(bytes(extensions(first)[0].value)) == {"temperature_c": 21.5}
    sim.submit(command(first))
    until(lambda: extensions(sim.inspect()) == [])
    second = sim.inspect()
    assert measured_ns(second) > 0
    assert second.model_revision == first.model_revision
    assert body_ids(second) == body_ids(first)
    assert body_names(second) == body_names(first)
    carriage = "world/world/left_mount/cartesian_pusher/base_link/carriage"
    assert position(second, carriage)[0] == pytest.approx(-0.4 + slide(second))


class CommandMujocoBackend(MujocoBackend):
    """A real physics backend with one test-only CBOR operation."""

    def reset(self):
        super().reset()
        self.count = 0

    def apply_action(self, joint_commands, cbor_commands):
        increments = []
        for command in cbor_commands:
            if (command.entity_id, command.key) != ("world", "increment"):
                raise ValueError("unsupported test operation")
            value = cbor2.loads(bytes(command.value))
            if type(value) is not int:
                raise ValueError("increment requires an integer")
            increments.append(value)
        super().apply_action(joint_commands, [])
        self.count += sum(increments)

    def read_cbor_observations(self, wall_ns: int):
        value = cbor2.dumps(self.count)
        return [NamedCbor("world", "count", value)]


@pytest.fixture
def cbor_action(command):
    def make(sample, *, with_joints=False):
        action = command(sample)
        if not with_joints:
            action.joint_commands = []
            action.joint_commands_length = 0
        value = cbor2.dumps(1)
        action.cbor_commands = [
            CborCommand(entity_id=WORLD_ID, key="increment", value_length=len(value), value=value)
        ]
        action.cbor_commands_length = 1
        return action

    return make


def test_a_cbor_action_executes_once_while_physics_keeps_advancing(make_sim, until, cbor_action):
    sim = make_sim(backend_type=CommandMujocoBackend)
    first = sim.inspect()
    action = cbor_action(first)
    sim.submit(action)
    until(handled(sim, 1))
    assert sim.status()["accepted_commands"] == 1
    sim.submit(action)
    until(handled(sim, 2))
    assert sim.status()["rejected_commands"] == 1
    state = sim.inspect()
    assert measured_ns(state) > measured_ns(first)
    assert cbor2.loads(bytes(extensions(state)[0].value)) == 1


@pytest.mark.parametrize("invalid", ["key", "payload", "joint", "bytes", "empty", "expired"])
def test_invalid_action_has_no_partial_effect(make_sim, until, cbor_action, invalid):
    sim = make_sim(backend_type=CommandMujocoBackend)
    action = cbor_action(sim.inspect(), with_joints=True)
    if invalid == "key":
        action.cbor_commands[0].key = "unknown"
    elif invalid == "payload":
        action.cbor_commands[0].value = cbor2.dumps("wrong type")
        action.cbor_commands[0].value_length = len(action.cbor_commands[0].value)
    elif invalid == "joint":
        action.joint_commands[0].position = 999
    elif invalid == "bytes":
        action.cbor_commands[0].value = b"\x01\x02"
        action.cbor_commands[0].value_length = 2
    elif invalid == "empty":
        action.joint_commands = action.cbor_commands = []
        action.joint_commands_length = action.cbor_commands_length = 0
    else:
        # It ended one nanosecond after the wall clock's epoch, long before any check.
        action.apply_at_ns = 0
        action.duration_ns = 1
    sim.submit(action)
    until(handled(sim, 1))
    assert sim.status()["rejected_commands"] == 1
    rejected = sim.inspect()
    assert cbor2.loads(bytes(extensions(rejected)[0].value)) == 0
    accepted = cbor_action(rejected, with_joints=True)
    accepted.joint_commands[0].position = 0
    sim.submit(accepted)
    until(handled(sim, 2))
    assert sim.status()["accepted_commands"] == 1
    after = sim.inspect()
    assert cbor2.loads(bytes(extensions(after)[0].value)) == 1
    assert slide(after) == pytest.approx(0)


def test_incremental_delivery_preserves_independent_full_samples(make_sim):
    full, changes = Queue(), Queue()
    sim = make_sim(
        on_observations=full.put,
        on_changes=changes.put,
        publish_changes=True,
        keyframe_interval=4,
        observation_hz=100,
    )
    packets = [changes.get() for _ in range(12)]
    assert any(p.incremental for p in packets)
    assert sum(not p.incremental for p in packets) >= 2
    for previous, current in pairwise(packets):
        if current.incremental:
            assert current.base_sequence == previous.sequence
    for _ in range(10):
        current = full.get()
        assert not current.incremental and "world/world/box_mount/box/box" in body_names(current)
    snapshot = sim.snapshot()
    assert not snapshot.incremental
    assert snapshot.sequence >= packets[-1].sequence


@pytest.mark.parametrize(
    "damage", ["missing_source", "negative_time", "negative_start", "empty_window"]
)
def test_invalid_action_is_rejected_before_it_can_reserve_a_future_slot(
    make_sim, until, after, command, command_horizon_ns, damage
):
    sim = make_sim(max_pending_commands=1)
    first = sim.inspect()
    action = command(first)
    action.apply_at_ns += command_horizon_ns // 2
    if damage == "missing_source":
        action.source_id = 0
    if damage == "negative_time":
        action.timestamp = unix_time(-1)
    if damage == "negative_start":
        action.apply_at_ns = -1
    if damage == "empty_window":
        action.duration_ns = 0
    sim.submit(action)
    # The one free slot takes the first valid future action; only the second finds it taken.
    for planner in range(2):
        later = command(first)
        later.source_id = zlib.crc32(f"planner-{planner}".encode())
        later.apply_at_ns += command_horizon_ns // 2
        sim.submit(later)
    until(handled(sim, 2))
    # Every submitted action has arrived by the next step.
    after(sim.inspect(), 2)
    assert sim.status()["rejected_commands"] == 2
    assert sim.status()["last_rejection"] == "too many commands waiting for their time"
    assert sim.status()["accepted_commands"] == 0


def test_an_immediate_command_runs_while_future_commands_fill_the_queue(
    make_sim, until, command, command_horizon_ns
):
    sim = make_sim(max_pending_commands=2)
    first = sim.inspect()
    for planner in range(3):
        later = command(first)
        later.source_id = zlib.crc32(f"planner-{planner}".encode())
        later.apply_at_ns += command_horizon_ns // 2
        sim.submit(later)
    sim.submit(command(first))
    until(handled(sim, 2))
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["rejected_commands"] == 1
    assert sim.status()["last_rejection"] == "too many commands waiting for their time"


class _FailingPlacement(MujocoBackend):
    def place(self, body, pose):
        raise RuntimeError("the engine died")


def test_a_backend_failure_reaches_the_caller_and_stops_physics(make_sim):
    sim = make_sim(backend_type=_FailingPlacement)
    with pytest.raises(RuntimeError, match="the engine died"):
        sim.place("world/world/box_mount/box/box", (0.2, 0.2, 0.4, 0, 0, 0, 1))
    assert sim.status()["status"] == "fault"
    with pytest.raises(RuntimeError, match="simulation stopped"):
        sim.inspect()


class _StuckStep(MujocoBackend):
    """Blocks its first step until interrupted; the test's events are the class's, as SimModule builds the instance."""

    stuck, released = threading.Event(), threading.Event()

    def step(self) -> None:
        _StuckStep.stuck.set()
        _StuckStep.released.wait()
        super().step()

    def interrupt(self) -> None:
        _StuckStep.released.set()


def test_stop_interrupts_a_backend_stuck_in_a_step(started):
    _StuckStep.stuck.clear()
    _StuckStep.released.clear()
    module = started(_StuckStep)
    _StuckStep.stuck.wait()
    module.stop()
    assert _StuckStep.released.is_set()


class _FailingStep(MujocoBackend):
    def step(self) -> None:
        raise RuntimeError("the engine died")


def test_a_physics_fault_while_running_announces_the_crash_once(started, crashes):
    module = started(_FailingStep)
    crashes.event.wait()
    assert module.status()["status"] == "fault"
    module.stop()
    assert [str(error) for error in crashes.announced] == ["the engine died"]


def test_a_publisher_fault_announces_the_crash_once(mujoco_usd, world, mocker, crashes):
    mocker.patch.object(Module, "start")
    module = SimModule(backend=MujocoBackend, scene=world)
    mocker.patch.object(module, "actions")
    mocker.patch.object(module, "epoch")
    mocker.patch.object(module, "observations").publish.side_effect = RuntimeError("link down")
    try:
        module.start()
        crashes.event.wait()
        status = module.status()
        assert status["status"] == "fault"
        assert status["publication_error"] == "RuntimeError('link down')"
    finally:
        module.stop()
    assert [str(error) for error in crashes.announced] == ["link down"]


def _slow_then_fast_then_slow(clock: SimpleNamespace):
    class Backend(MujocoBackend):
        steps = 0

        def step(self) -> None:
            super().step()
            # A 2 ms step that costs 4 ms runs at half real time; one that costs 2 ms keeps up.
            Backend.steps += 1
            clock.now_s += 0.004 if Backend.steps < 1000 or Backend.steps >= 2000 else 0.002

    return Backend


def test_running_below_real_time_warns_once_per_slowdown(started, mocker):
    # A monotonic clock that only the backend's steps move.
    clock = SimpleNamespace(now_s=0.0)
    mocker.patch(
        "dimos.sim2.modules.sim.time",
        SimpleNamespace(time_ns=time.time_ns, monotonic=lambda: clock.now_s),
    )
    second = threading.Event()
    slow: list[str] = []

    def warn(message, **_) -> None:
        # A loaded machine may also warn that publishing fell behind; only the real-time warnings count here.
        if message == "Simulation is running below real time":
            slow.append(message)
            if len(slow) == 2:
                second.set()

    mocker.patch("dimos.sim2.modules.sim.logger.warning", side_effect=warn)
    module = started(_slow_then_fast_then_slow(clock), pace_to_wall_time=False)
    second.wait()
    module.stop()
    # Four slow windows, then four at real time, then the second slowdown.
    assert len(slow) == 2
    assert module.status()["repeated_warnings"] >= 3


def test_falling_behind_warns_again_after_the_publisher_caught_up(started, mocker):
    gate, published, dropping = threading.Event(), Queue(), Queue()

    def publish(sample) -> None:
        gate.wait()
        published.put(sample)

    mocker.patch(
        "dimos.sim2.modules.sim.logger.warning",
        side_effect=lambda message, **_: dropping.put(message),
    )
    # Off wall time, so a loaded machine never also warns that physics fell behind the wall clock.
    module = started(wall_time=False)
    module.observations.publish.side_effect = publish
    try:
        assert dropping.get() == "Simulation publication is falling behind; dropping observations"
        gate.set()
        # More than the buffer holds, so physics has queued samples without dropping since.
        for _ in range(module.config.observation_buffer * 4):
            published.get()
        gate.clear()
        assert dropping.get() == "Simulation publication is falling behind; dropping observations"
    finally:
        gate.set()


class _BrokenInterrupt(MujocoBackend):
    def interrupt(self) -> None:
        raise RuntimeError("cannot interrupt")


def test_stop_closes_the_module_even_when_physics_fails_to_stop(mocker):
    module = SimModule(backend=_BrokenInterrupt)
    closed = mocker.spy(Module, "stop")
    with pytest.raises(RuntimeError, match="cannot interrupt"):
        module.stop()
    closed.assert_called_once()


def test_the_world_usd_names_its_assets_by_absolute_path(started, tmp_path, monkeypatch):
    (tmp_path / "mesh.usda").write_text('#usda 1.0\n(defaultPrim = "shape")\ndef Cube "shape" {}\n')
    (tmp_path / "room.usda").write_text(
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        '    def Xform "object" (prepend references = @./mesh.usda@) {}\n}\n'
    )
    monkeypatch.chdir(tmp_path)
    module = started(scene=Path("room.usda"))
    assert f"@{tmp_path.resolve() / 'mesh.usda'}@" in module.get_world_usd()


def test_a_flood_of_commands_is_rejected_at_the_door(mocker):
    warning = mocker.patch("dimos.sim2.modules.sim.logger.warning")
    module = SimModule(backend=MujocoBackend, max_arriving_commands=2)
    flood = MagicMock()
    for _ in range(5):
        module.submit(flood)
    assert module.status()["rejected_commands"] == 3
    assert module.status()["last_rejection"] == "too many commands arriving at once"
    # One warning for the flood; its repeats only count.
    warning.assert_called_once_with(
        "Simulation command rejected", reason="too many commands arriving at once"
    )
    assert module.status()["repeated_warnings"] == 2
    module.stop()


def test_a_warning_logs_again_only_when_its_reason_changes(started, mocker, command):
    warning = mocker.patch("dimos.sim2.modules.sim.logger.warning")
    # Unpaced steps serve each request right before the step takes its commands; a day-long report window adds no slow-step warning.
    module = started(wall_time=False, pace_to_wall_time=False, real_time_window_s=24 * 60 * 60)
    warned = mocker.spy(module, "_warn")
    good = command(module.inspect())
    empty = command(module.inspect())
    # Each submitted action needs its own send time; a repeat looks like a replay.
    empty.timestamp = unix_time(measured_ns(good) + 1)
    empty.joint_commands, empty.joint_commands_length = [], 0
    for action in (good, good, good, empty, good, good):
        module.submit(action)
    # A request runs before the step's commands, so by the second one this step has taken them all.
    module.inspect()
    module.inspect()
    assert module.status()["rejected_commands"] == 5
    assert [
        call.kwargs["reason"]
        for call in warning.call_args_list
        if call.args == ("Simulation command rejected",)
    ] == [
        "duplicate or out-of-order command",
        "empty action",
        "duplicate or out-of-order command",
    ]
    # The rejections' two repeats; a loaded machine's unpaced steps may also outrun publication and repeat that warning.
    rejections = [
        call.args[1]
        for call in warned.call_args_list
        if call.args[0] == "Simulation command rejected"
    ]
    assert sum(previous == reason for previous, reason in pairwise(rejections)) == 2
    assert module.status()["repeated_warnings"] >= 2


def test_a_scene_that_fails_to_load_fails_startup_instead_of_leaving_callers_waiting(
    mocker, tmp_path
):
    mocker.patch.object(Module, "start")
    module = SimModule(backend=MujocoBackend, scene=tmp_path / "robot.urdf")
    mocker.patch.object(module, "actions")
    try:
        with pytest.raises(ValueError):
            module.start()
        assert module.status()["status"] == "fault"
        with pytest.raises(ValueError):
            module.snapshot()
    finally:
        module.stop()


def test_a_provider_that_crashed_before_start_returned_fails_start(mocker):
    mocker.patch.object(Module, "start")
    module = SimModule(backend=MujocoBackend, deployed_modules=("scene",))
    mocker.patch.object(module, "actions")
    crashed = ModuleEvent(
        event="module_crashed", name="scene", rpc_name="scene", timestamp=0, error="boom"
    )
    mocker.patch.object(module, "watch_modules", side_effect=lambda receive: receive(crashed))
    try:
        with pytest.raises(RuntimeError, match="scene"):
            module.start()
        assert module.status()["status"] == "fault"
    finally:
        module.stop()


def test_the_world_announces_it_started_with_epoch_zero(started):
    module = started()
    module.epoch.publish.assert_called_once()
    assert module.epoch.publish.call_args.args[0].data == 0


def test_a_deferred_scene_that_fails_to_compose_announces_the_crash(mocker, crashes):
    mocker.patch.object(Module, "start")
    module = SimModule(backend=MujocoBackend, deployed_modules=("scene",))
    mocker.patch.object(module, "actions")
    providers: list = []
    mocker.patch.object(module, "watch_modules", side_effect=providers.append)
    invalid = ValueError("invalid scene")
    mocker.patch("dimos.sim2.modules.sim.compose_scene", side_effect=invalid)
    try:
        module.start()
        started = ModuleEvent(event="module_started", name="scene", rpc_name="scene", timestamp=0)
        with pytest.raises(ValueError, match="invalid scene"):
            providers[0](started)
        assert crashes.announced == [invalid]
        assert module.status()["status"] == "fault"
        with pytest.raises(ValueError, match="invalid scene"):
            module.snapshot()
    finally:
        module.stop()


def test_the_world_usd_is_served_while_physics_is_still_compiling(mujoco_usd, world, mocker):
    compiling, compiled = threading.Event(), threading.Event()

    class _StillCompiling(MujocoBackend):
        def load(self, scene, dt_ns):
            compiling.set()
            compiled.wait()
            super().load(scene, dt_ns)

    mocker.patch.object(Module, "start")
    module = SimModule(backend=_StillCompiling, scene=world)
    for stream in ("actions", "observations", "changes", "epoch"):
        mocker.patch.object(module, stream)
    starting = threading.Thread(target=module.start)
    starting.start()
    try:
        compiling.wait()
        assert module.get_world_usd() == world.usd
    finally:
        compiled.set()
        starting.join()
        module.stop()


def test_the_world_neither_steps_nor_publishes_until_every_sensor_has_loaded_it(
    mujoco_usd, world, mocker
):
    mocker.patch.object(Module, "start")
    module = SimModule(backend=MujocoBackend, deployed_modules=("scene", "camera", "agent"))
    for stream in ("actions", "observations", "changes", "epoch"):
        mocker.patch.object(module, stream)
    published = threading.Event()
    module.observations.publish.side_effect = lambda _: published.set()
    watchers: list = []
    mocker.patch.object(module, "watch_modules", side_effect=watchers.append)
    mocker.patch("dimos.sim2.modules.sim.compose_scene", return_value=world)

    def event(kind: str, name: str, rpcs: tuple[str, ...] = ()) -> ModuleEvent:
        return ModuleEvent(event=kind, name=name, rpc_name=name, timestamp=0, rpcs=rpcs)

    composing = threading.Thread(
        target=lambda: [
            watchers[0](event("module_started", name, rpcs))
            for name, rpcs in [("scene", ()), ("camera", ("has_loaded_world",)), ("agent", ())]
        ]
    )
    try:
        module.start()
        composing.start()
        # Built, and its world served to the camera, but the camera has not loaded it yet.
        module._ready.result()
        assert module.get_world_usd() == world.usd
        stepped_before = module.status()["sim_time_ns"]
        module.observations.publish.assert_not_called()
        module.epoch.publish.assert_not_called()

        # A module that is no sensor (the agent) never holds the world back.
        watchers[1](event("module_ready", "camera", ("has_loaded_world",)))
        published.wait()
        module.epoch.publish.assert_called_once()
    finally:
        module.stop()
        composing.join()
    assert stepped_before == 0
