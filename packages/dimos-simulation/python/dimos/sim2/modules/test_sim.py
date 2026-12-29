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

from itertools import pairwise
from queue import Queue
import threading

import cbor2
import pytest

from dimos.core.module import Module
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.contacts import CONTACT_STATE
from dimos.sim2.geometry.poses import poses_by_id
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.state import PATH, WORLD_ID, body_names, hashed_id, joint_names, joint_rows

SLIDE = "world/world/left_mount/cartesian_pusher/joints/slide_x"


@pytest.fixture
def ticks() -> Queue[WorldState]:
    """Every observation the test's simulations publish."""
    return Queue()


@pytest.fixture
def make_sim(make_sim, ticks):
    def deploy(**settings):
        settings.setdefault("on_observations", ticks.put)
        # Its own clock: on wall time a slow machine drops sim time that a command's schedule counts on.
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


def slide(state: WorldState, *, velocity: bool = False) -> float:
    """The left pusher's slide position (or velocity) in ``state``."""
    return float(joint_rows(state)[joint_names(state).index(SLIDE), 1 if velocity else 0])


def extensions(state: WorldState) -> list[CborObservation]:
    """``state``'s properties other than its entities' paths."""
    return [prop for prop in state.cbor_observations if prop.key != PATH]


def test_physics_advances_without_any_controller(make_sim, until):
    sim = make_sim()
    start = sim.inspect().header.time_ns
    until(lambda: sim.status()["time_ns"] >= start + 100_000_000)
    assert sim.status()["status"] == "running"
    assert sim.status()["accepted_commands"] == 0
    assert sim.status()["epoch"] == 0


def test_independent_controllers_in_one_burst_reach_physics(make_sim, command, until):
    sim, actions = make_sim(with_actions=True)
    observation = sim.inspect()
    commands = []
    for name in joint_names(observation):
        if name.endswith("/slide_x"):
            action = command(observation, names=(name,))
            action.header.source_id = hashed_id(name)
            commands.append(action)
    assert len(commands) == 2
    for action in commands:
        actions.publish(action)
    until(lambda: sim.status()["accepted_commands"] == 2)
    assert sim.status()["rejected_commands"] == 0


def test_delayed_valid_action_applies_without_rewinding_or_waiting(make_sim, command, until):
    sim = make_sim(joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    sample = sim.inspect()
    until(lambda: sim.status()["time_ns"] >= sample.header.time_ns + 100_000_000)
    sim.submit(command(sample, positions=(0.3,)))
    until(lambda: slide(sim.inspect()) > 0.1)
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["late_commands"] == 1
    assert sim.status()["rejected_commands"] == 0


def test_nondivisible_export_rate_has_no_rounding_drift(make_sim):
    stamps = Queue()
    make_sim(on_observations=lambda sample: stamps.put(sample.header.time_ns), observation_hz=200)
    values = [stamps.get() for _ in range(8)]
    step, period = 2_000_000, 5_000_000
    # Each sample is the first step at or after a 5 ms mark; a dropped sample only leaves a gap.
    assert all(t % step == 0 and t // period != (t - step) // period for t in values)
    assert all(b > a for a, b in pairwise(values))


def test_source_limit_preserves_existing_controllers_and_replay_protection(
    make_sim, command, until
):
    sim = make_sim(max_command_sources=1)
    first = command(sim.inspect())
    sim.submit(first)
    until(lambda: sim.status()["accepted_commands"] == 1)
    second = command(sim.inspect())
    second.header.source_id = hashed_id("another-controller")
    sim.submit(second)
    sim.submit(first)
    sim.submit(command(sim.inspect()))
    until(lambda: sim.status()["rejected_commands"] == 2)
    until(lambda: sim.status()["accepted_commands"] == 2)


def test_wrong_clock_and_duplicate_commands_are_rejected(make_sim, command, until):
    sim = make_sim()
    header = sim.inspect().header
    wrong = command(header)
    wrong.header.clock_id = hashed_id("other-simulation")
    good = command(header)
    sim.submit(wrong)
    sim.submit(good)
    sim.submit(good)
    until(lambda: sim.status()["rejected_commands"] == 2)
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["error"] == ""


def test_future_action_waits_for_its_time_without_stalling_physics(make_sim, command, until):
    sim = make_sim(joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    initial = sim.inspect()
    action = command(initial, positions=(0.3,))
    action.apply_at_ns += 500_000_000
    sim.submit(action)
    until(lambda: sim.status()["time_ns"] >= initial.header.time_ns + 100_000_000)
    before = sim.inspect()
    assert before.header.time_ns < action.apply_at_ns
    assert slide(before) == pytest.approx(0)
    until(lambda: sim.status()["accepted_commands"] == 1)
    assert sim.inspect().header.time_ns >= action.apply_at_ns
    until(lambda: slide(sim.inspect()) > 0.1)


def test_command_expiry_holds_motor_while_physics_continues(make_sim, command, until):
    sim = make_sim(joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    action = command(sim.inspect(), positions=(0.6,), ttl=0.1)
    # Start later so RPC delivery never eats into the 100 ms window.
    action.apply_at_ns += 500_000_000
    action.valid_until_ns += 500_000_000
    sim.submit(action)
    until(lambda: sim.status()["expired_targets"] == 1)
    # Holding changes the target, not the velocity, so check a settled hold one simulated second later.
    until(lambda: sim.status()["time_ns"] >= action.valid_until_ns + 1_000_000_000)
    state = sim.inspect()
    assert 0 < slide(state) < 0.55
    assert abs(slide(state, velocity=True)) < 0.05
    until(lambda: sim.status()["time_ns"] >= state.header.time_ns + 200_000_000)
    held = sim.inspect()
    assert joint_rows(held)[:, 0] == pytest.approx(joint_rows(state)[:, 0], abs=0.005)
    assert abs(slide(held, velocity=True)) < 0.05
    assert sim.status()["status"] == "running"


def test_new_run_rejects_previous_commands(make_sim, command, until):
    first = make_sim()
    old = command(first.inspect())
    first.stop()
    second = make_sim()
    assert second.inspect().header.clock_id != old.header.clock_id
    second.submit(old)
    until(lambda: second.status()["rejected_commands"] == 1)
    assert second.status()["accepted_commands"] == 0


def test_place_is_atomic_and_does_not_restart_time(make_sim):
    sim = make_sim()
    before = sim.inspect()
    with pytest.raises(ValueError, match="free root"):
        sim.place(
            "world/world/left_mount/cartesian_pusher/base_link/carriage/tool",
            (0.2, 0.2, 0.4, 0, 0, 0, 1),
        )
    placed = sim.place("world/world/box_mount/box/box", (0.2, 0.2, 0.4, 0, 0, 0, 1))
    position = poses_by_id(placed)["world/world/box_mount/box/box"].position
    assert (position.x, position.y, position.z) == pytest.approx((0.2, 0.2, 0.4))
    assert placed.header.epoch == before.header.epoch
    assert placed.header.time_ns >= before.header.time_ns


def test_a_very_slow_world_answers_requests_without_waiting_for_a_step(make_sim):
    # A step comes due every ~23 days, so every answer here comes from a wake, never from a step.
    sim = make_sim(wall_time=True, speed=1e-9)
    start = sim.snapshot()
    placed = sim.place("world/world/box_mount/box/box", (0.2, 0.2, 0.4, 0, 0, 0, 1))
    assert placed.header.time_ns == start.header.time_ns
    assert sim.inspect().header.time_ns == start.header.time_ns
    # The fixture's teardown stops it, which a sleeping wall-time loop must also wake for.


def test_a_request_never_makes_a_paced_world_step_early(make_sim):
    # A step every ~12 days on its own paced clock: a request may wake the loop but never takes a step.
    sim = make_sim(dt_ns=10**15, observation_hz=1e-7)
    start = sim.inspect().header.time_ns
    for _ in range(5):
        assert sim.inspect().header.time_ns == start


def test_pacing_off_runs_its_own_clock_even_with_wall_time_on(make_sim, until):
    sim = make_sim(wall_time=True, pace_to_wall_time=False)
    until(lambda: sim.status()["sim_time_ns"] > 0)
    status = sim.status()
    # On its own clock a stamp is the sim time itself; on wall time it would be a wall-clock date.
    assert status["time_ns"] == status["sim_time_ns"]
    assert status["dropped_ns"] == 0


def test_placement_reaches_observers_without_a_controller(make_sim) -> None:
    samples: Queue[WorldState] = Queue()
    sim = make_sim(on_observations=samples.put, observation_hz=50)
    box = "world/world/box_mount/box/box"
    before = samples.get()
    assert poses_by_id(before)[box].position.x != pytest.approx(0.2)
    placed = sim.place(box, (0.2, 0.2, 0.4, 0, 0, 0, 1))
    # Skip samples still in transit from before the placement.
    after = samples.get()
    while after.header.sequence <= placed.header.sequence:
        after = samples.get()
    assert after.header.epoch == before.header.epoch
    assert after.header.time_ns > placed.header.time_ns
    position = poses_by_id(after)[box].position
    assert (position.x, position.y) == pytest.approx((0.2, 0.2))
    assert sim.status()["accepted_commands"] == 0


class ExtendedMujocoBackend(MujocoBackend):
    """Optional truth disappears when the pusher leaves its starting position."""

    def read_cbor_observations(self, acquired_at_wall_ns: int):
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


def test_complete_state_replaces_extensions_and_keeps_one_acquisition(make_sim, command, until):
    sim = make_sim(backend_type=ExtendedMujocoBackend, observation_hz=50)
    first = sim.inspect()
    assert isinstance(first, WorldState)
    assert cbor2.loads(bytes(extensions(first)[0].value)) == {"temperature_c": 21.5}
    sim.submit(command(first))
    until(lambda: not extensions(sim.inspect()))
    second = sim.inspect()
    assert extensions(second) == []
    assert second.acquired_at_wall_ns > 0
    assert second.model_revision == first.model_revision
    assert list(second.body_ids) == list(first.body_ids)
    assert body_names(second) == body_names(first)
    q = slide(second)
    assert poses_by_id(second)[
        "world/world/left_mount/cartesian_pusher/base_link/carriage"
    ].position.x == pytest.approx(-0.4 + q)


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

    def read_cbor_observations(self, acquired_at_wall_ns: int):
        value = cbor2.dumps(self.count)
        return [NamedCbor("world", "count", value)]


@pytest.fixture
def cbor_action(command):
    def make(header, *, with_joints=False):
        action = command(header)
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


def test_cbor_stream_executes_once_while_physics_keeps_advancing(make_sim, cbor_action, until):
    sim, actions = make_sim(backend_type=CommandMujocoBackend, with_actions=True)
    first = sim.inspect()
    action = cbor_action(first)
    actions.publish(action)
    until(lambda: sim.status()["accepted_commands"] == 1)
    actions.publish(action)
    until(lambda: sim.status()["rejected_commands"] == 1)
    state = sim.inspect()
    assert state.header.time_ns > first.header.time_ns
    assert cbor2.loads(bytes(extensions(state)[0].value)) == 1


@pytest.mark.parametrize("invalid", ["key", "payload", "joint", "bytes", "empty", "expired"])
def test_invalid_action_has_no_partial_effect(make_sim, cbor_action, invalid, until):
    sim = make_sim(backend_type=CommandMujocoBackend)
    action = cbor_action(sim.inspect(), with_joints=True)
    if invalid == "key":
        action.cbor_commands[0].key = "unknown"
    elif invalid == "payload":
        action.cbor_commands[0].value = cbor2.dumps("wrong type")
        action.cbor_commands[0].value_length = len(action.cbor_commands[0].value)
    elif invalid == "joint":
        action.joint_commands[0].values[0] = 999
    elif invalid == "bytes":
        action.cbor_commands[0].value = b"\x01\x02"
        action.cbor_commands[0].value_length = 2
    elif invalid == "empty":
        action.joint_commands = action.cbor_commands = []
        action.joint_commands_length = action.cbor_commands_length = 0
    else:
        action.valid_until_ns = 0
    sim.submit(action)
    until(lambda: sim.status()["rejected_commands"] == 1)
    rejected = sim.inspect()
    assert cbor2.loads(bytes(extensions(rejected)[0].value)) == 0
    accepted = cbor_action(rejected, with_joints=True)
    accepted.joint_commands[0].values[0] = 0
    sim.submit(accepted)
    until(lambda: sim.status()["accepted_commands"] == 1)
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
            assert current.base_sequence == previous.header.sequence
    for _ in range(10):
        current = full.get()
        assert not current.incremental and "world/world/box_mount/box/box" in body_names(current)
    snapshot = sim.snapshot()
    assert not snapshot.incremental
    assert snapshot.header.sequence >= packets[-1].header.sequence


@pytest.mark.parametrize(
    "damage", ["missing_source", "negative_time", "missing_basis", "empty_window"]
)
def test_invalid_action_is_rejected_before_it_can_reserve_a_future_slot(
    make_sim, command, damage, until
):
    sim = make_sim()
    action = command(sim.inspect())
    action.apply_at_ns += 5_000_000_000
    action.valid_until_ns += 5_000_000_000
    if damage == "missing_source":
        action.header.source_id = 0
    if damage == "negative_time":
        action.header.time_ns = -1
    if damage == "missing_basis":
        action.based_on_time_ns = -1
    if damage == "empty_window":
        action.valid_until_ns = action.apply_at_ns
    sim.submit(action)
    until(lambda: sim.status()["rejected_commands"] == 1)
    assert sim.status()["accepted_commands"] == 0
    assert sim.status()["status"] == "running"


def test_an_immediate_command_runs_while_future_commands_fill_the_queue(make_sim, command, until):
    sim = make_sim(max_pending_commands=2)
    first = sim.inspect()
    for planner in range(3):
        later = command(first)
        later.header.source_id = hashed_id(f"planner-{planner}")
        later.apply_at_ns += 5_000_000_000
        later.valid_until_ns += 5_000_000_000
        sim.submit(later)
    sim.submit(command(sim.inspect()))
    until(lambda: sim.status()["accepted_commands"] == 1)
    assert sim.status()["rejected_commands"] == 1
    assert sim.status()["last_rejection"] == "too many commands waiting for their time"


def test_an_explicit_scene_measures_the_contacts_it_asks_for(make_sim, until):
    sim = make_sim(object_contact_rates={"*": 50})
    until(lambda: any(prop.key == CONTACT_STATE for prop in sim.snapshot().cbor_observations))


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
    def __init__(self) -> None:
        super().__init__()
        self.stuck, self.released = threading.Event(), threading.Event()

    def step(self) -> None:
        self.stuck.set()
        self.released.wait()
        super().step()

    def interrupt(self) -> None:
        self.released.set()


def test_stop_interrupts_a_backend_stuck_in_a_step(mujoco_usd, world):
    module = SimModule(backend=_StuckStep, scene=world)
    module._scene = world
    module._start_physics()
    backend = module._backend
    assert isinstance(backend, _StuckStep)
    backend.stuck.wait()
    module.stop()
    assert backend.released.is_set()


class _BrokenInterrupt(MujocoBackend):
    def interrupt(self) -> None:
        raise RuntimeError("cannot interrupt")


def test_stop_closes_the_module_even_when_physics_fails_to_stop(mocker):
    module = SimModule(backend=_BrokenInterrupt)
    closed = mocker.spy(Module, "stop")
    with pytest.raises(RuntimeError, match="cannot interrupt"):
        module.stop()
    closed.assert_called_once()


def test_the_world_usd_names_its_assets_by_absolute_path(tmp_path, monkeypatch):
    (tmp_path / "mesh.usda").write_text('#usda 1.0\n(defaultPrim = "shape")\ndef Cube "shape" {}\n')
    (tmp_path / "room.usda").write_text(
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        '    def Xform "object" (prepend references = @./mesh.usda@) {}\n}\n'
    )
    monkeypatch.chdir(tmp_path)
    module = SimModule(backend=MujocoBackend)
    module._scene = UsdModel.from_file("room.usda")
    module._composed.set_result(None)
    try:
        assert f"@{tmp_path.resolve() / 'mesh.usda'}@" in module.get_world_usd()
    finally:
        module.stop()


def test_a_flood_of_commands_is_rejected_at_the_door(mocker):
    module = SimModule(backend=MujocoBackend, max_arriving_commands=2)
    flood = mocker.Mock()
    for _ in range(5):
        module.submit(flood)
    assert module.status()["rejected_commands"] == 3
    assert module.status()["last_rejection"] == "too many commands arriving at once"
    module.stop()
