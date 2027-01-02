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

from itertools import pairwise
import math
from queue import Queue
from time import monotonic

import cbor2
import pytest

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.contacts import CONTACT_STATE
from dimos.sim2.modules.sim import MAX_QUEUED_COMMANDS, SimModule
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.state import entity_id, entity_paths, source_id, timestamp, wall_time_ns
from dimos.sim2.utils.poses import poses_by_id
from dimos.utils.testing.waiting import wait_until


def test_first_acquisition_excludes_scene_load_time(mujoco_usd, world, mocker, request):
    clock = mocker.patch("dimos.sim2.modules.sim.time")
    clock.time_ns.return_value = 1_000_000_000
    sim = SimModule(scene=world, backend=MujocoBackend)
    request.addfinalizer(sim.stop)
    sim._scene = world
    load = sim._backend.load

    def compile_scene(*args):
        load(*args)
        clock.time_ns.return_value += 337_000_000

    mocker.patch.object(sim._backend, "load", side_effect=compile_scene)
    sim._load()
    # The first sample falls on the 2 ms grid at the end of loading.
    assert wall_time_ns(sim._inspect()) == 1_336_000_000


def test_explicit_scene_reports_requested_contacts(make_sim):
    sim = make_sim(object_contact_rates={"box": 25})
    assert any(prop.key == CONTACT_STATE for prop in sim.snapshot().cbor_observations)


def test_physics_advances_without_any_controller(make_sim):
    sim = make_sim()
    start = wall_time_ns(sim.inspect())
    wait_until(lambda: sim.status()["time_ns"] >= start + 100_000_000, timeout=3)
    assert sim.status()["status"] == "running"
    assert sim.status()["accepted_commands"] == 0


def test_independent_controllers_in_one_burst_reach_physics(make_sim, command):
    sim, actions = make_sim(with_actions=True)
    observation = sim.inspect()
    commands = []
    paths = entity_paths(observation)
    for joint in observation.joints:
        name = paths[joint.entity_id]
        if name.endswith("/slide_x"):
            action = command(observation, names=(name,))
            action.source_id = source_id(name)
            commands.append(action)
    assert len(commands) == 2
    for action in commands:
        actions.publish(action)
    wait_until(lambda: sim.status()["accepted_commands"] == 2, timeout=3)
    assert sim.status()["rejected_commands"] == 0


def test_delayed_valid_action_applies_without_rewinding_or_waiting(make_sim, command):
    sim = make_sim(joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    sample = sim.inspect()
    wait_until(lambda: sim.status()["time_ns"] >= wall_time_ns(sample) + 100_000_000, timeout=3)
    sim.submit(command(sample, positions=(0.3,)))
    wait_until(lambda: sim.inspect().joints[0].position > 0.1, timeout=3)
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["late_commands"] == 1
    assert sim.status()["rejected_commands"] == 0


def test_nondivisible_export_rate_has_no_rounding_drift(make_sim):
    stamps = Queue()
    make_sim(on_observations=lambda sample: stamps.put(wall_time_ns(sample)), observation_hz=200)
    values = [stamps.get(timeout=3) for _ in range(8)]
    assert all(t % 2_000_000 == 0 for t in values)
    assert [b - a for a, b in pairwise(values)] in (
        [6_000_000, 4_000_000] * 3 + [6_000_000],
        [4_000_000, 6_000_000] * 3 + [4_000_000],
    )


def test_source_limit_preserves_existing_controllers_and_replay_protection(make_sim, command):
    sim = make_sim(max_command_sources=1)
    first = command(sim.inspect())
    sim.submit(first)
    wait_until(lambda: sim.status()["accepted_commands"] == 1, timeout=3)
    second = command(sim.inspect())
    second.source_id = source_id("another-controller")
    sim.submit(second)
    sim.submit(first)
    sim.submit(command(sim.inspect()))
    wait_until(lambda: sim.status()["rejected_commands"] == 2, timeout=3)
    wait_until(lambda: sim.status()["accepted_commands"] == 2, timeout=3)


def test_expired_and_duplicate_commands_are_rejected(make_sim, command):
    sim = make_sim()
    sample = sim.inspect()
    expired = command(sample, ttl=0.01)
    wait_until(
        lambda: sim.status()["time_ns"] >= expired.apply_at_ns + expired.duration_ns, timeout=3
    )
    good = command(sample)
    sim.submit(expired)
    sim.submit(good)
    sim.submit(good)
    wait_until(lambda: sim.status()["rejected_commands"] == 2, timeout=3)
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["error"] == ""


def test_future_action_waits_for_its_time_without_stalling_physics(make_sim, command):
    sim = make_sim(joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    initial = sim.inspect()
    action = command(initial, positions=(0.3,))
    action.apply_at_ns += 500_000_000
    sim.submit(action)
    wait_until(lambda: sim.status()["time_ns"] >= wall_time_ns(initial) + 100_000_000, timeout=3)
    before = sim.inspect()
    assert wall_time_ns(before) < action.apply_at_ns
    assert before.joints[0].position == pytest.approx(0)
    wait_until(lambda: sim.status()["accepted_commands"] == 1, timeout=3)
    assert wall_time_ns(sim.inspect()) >= action.apply_at_ns
    wait_until(lambda: sim.inspect().joints[0].position > 0.1, timeout=3)


def test_command_expiry_holds_motor_while_physics_continues(stepped_sim, command):
    sim = stepped_sim

    def advance_until(time_ns):
        # The same per-step loop _run() uses, minus its wall-clock pacing.
        while sim._time_ns < time_ns:
            sim._apply_commands()
            sim._step()

    action = command(sim._inspect(), positions=(0.6,), ttl=0.1)
    # Schedule it a bit ahead, like a real controller would, not immediately due.
    action.apply_at_ns += 500_000_000
    sim.submit(action)
    advance_until(action.apply_at_ns + action.duration_ns)
    assert sim.status()["expired_targets"] == 0
    advance_until(action.apply_at_ns + action.duration_ns + sim.config.dt_ns)
    assert sim.status()["expired_targets"] == 1
    # Holding changes the PD target, not the joint's instantaneous velocity.
    # Observe a settled hold over a stepped interval, not a wall-clock wait.
    advance_until(action.apply_at_ns + action.duration_ns + 1_000_000_000)
    state = sim._inspect()
    assert 0 < state.joints[0].position < 0.55
    assert abs(state.joints[0].velocity) < 0.05
    advance_until(wall_time_ns(state) + 200_000_000)
    held = sim._inspect()
    assert held.joints[0].position == pytest.approx(state.joints[0].position, abs=0.005)
    assert abs(held.joints[0].velocity) < 0.05
    assert sim.status()["status"] == "running"


@pytest.fixture
def stepped_sim(mujoco_usd, world):
    module = SimModule(
        scene=world,
        backend=MujocoBackend,
        joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
    )
    module._scene = world
    module._load()
    try:
        yield module
    finally:
        module.stop()


def test_full_future_schedule_does_not_block_another_controller(stepped_sim, command):
    sim = stepped_sim
    sample = sim._inspect()
    for sequence in range(MAX_QUEUED_COMMANDS):
        future = command(sample)
        # Each queued command needs its own send time; a repeat looks like a replay.
        future.timestamp = timestamp(wall_time_ns(sample) + sequence)
        future.apply_at_ns += 2 * sim.config.dt_ns
        sim.submit(future)
    sim._apply_commands()
    sim._step()

    now = sim._inspect()
    overflow = command(now)
    overflow.timestamp = timestamp(wall_time_ns(now) + MAX_QUEUED_COMMANDS)
    overflow.apply_at_ns += 2 * sim.config.dt_ns
    sim.submit(overflow)
    immediate = command(now)
    immediate.duration_ns = sim.config.dt_ns
    immediate.source_id = source_id("other")
    sim.submit(immediate)
    sim._apply_commands()
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["rejected_commands"] == 1

    sim._step()
    sim._apply_commands()
    assert sim.status()["accepted_commands"] == MAX_QUEUED_COMMANDS + 1


@pytest.mark.parametrize("gap_steps", [0, 1])
def test_effort_windows_use_scheduled_start_even_for_late_delivery(stepped_sim, command, gap_steps):
    sim = stepped_sim
    sample = sim._inspect()
    step = sim.config.dt_ns

    def effort_target(sequence, start, effort):
        packet = command(
            sample,
            positions=(math.nan,),
            velocity=math.nan,
            kp=math.nan,
            kd=math.nan,
            effort=effort,
        )
        # Each target needs its own send time; a repeat looks like a replay.
        packet.timestamp = timestamp(wall_time_ns(sample) + sequence)
        packet.apply_at_ns = wall_time_ns(sample) + start
        packet.duration_ns = 2 * step
        return SimActions.lcm_decode(packet.lcm_encode())

    first = effort_target(1, step, 1.5)
    second = effort_target(2, (3 + gap_steps) * step, -0.75)
    # Both samples reference the same observation. The first is delivered a step late.
    sim._step()
    sim._step()
    sim.submit(first)
    sim.submit(second)
    measured = []
    for _ in range(3 + gap_steps):
        sim._apply_commands()
        sim._step()
        measured.append(sim._inspect().joints[0].effort)
    assert measured[0] == pytest.approx(1.5)
    assert measured[-2:] == pytest.approx([-0.75, -0.75])
    assert sim.status()["late_commands"] == 1
    # A late command expires on its original schedule. A contiguous replacement avoids a hold.
    assert sim.status()["expired_targets"] == gap_steps
    sim._apply_commands()
    sim._step()
    assert sim.status()["expired_targets"] == gap_steps + 1
    assert sim.status()["accepted_commands"] == 2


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
    assert wall_time_ns(placed) >= wall_time_ns(before)


def test_placement_reaches_observers_without_a_controller(make_sim) -> None:
    samples: Queue[WorldState] = Queue()
    sim = make_sim(on_observations=samples.put, observation_hz=50)
    box = "world/world/box_mount/box/box"
    before = samples.get(timeout=3)
    assert poses_by_id(before)[box].position.x != pytest.approx(0.2)
    placed = sim.place(box, (0.2, 0.2, 0.4, 0, 0, 0, 1))
    # Older samples may still be in transit. Check the first acquisition after
    # the RPC, including any physics steps between the RPC and the next sample.
    deadline = monotonic() + 3
    while (remaining := deadline - monotonic()) > 0:
        after = samples.get(timeout=remaining)
        if after.sequence > placed.sequence:
            break
    else:
        pytest.fail("No new observation after placement")
    assert wall_time_ns(after) > wall_time_ns(placed)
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
        return [
            CborObservation(
                entity_id=entity_id("world/world/box_mount/box/box"),
                key="thermal",
                value_length=len(value),
                value=value,
            )
        ]


def test_complete_state_replaces_extensions_and_keeps_one_acquisition(make_sim, command):
    sim = make_sim(backend_type=ExtendedMujocoBackend, observation_hz=50)
    first = sim.inspect()
    assert isinstance(first, WorldState)
    thermal = next(row for row in first.cbor_observations if row.key == "thermal")
    assert cbor2.loads(thermal.value) == {"temperature_c": 21.5}
    sim.submit(command(first))
    wait_until(
        lambda: all(row.key != "thermal" for row in sim.inspect().cbor_observations), timeout=3
    )
    second = sim.inspect()
    assert all(row.key == "path" for row in second.cbor_observations)
    assert wall_time_ns(second) > 0
    assert second.model_revision == first.model_revision
    assert entity_paths(second) == entity_paths(first)
    identity = entity_id("world/world/left_mount/cartesian_pusher/joints/slide_x")
    q = next(joint.position for joint in second.joints if joint.entity_id == identity)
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
            if (command.entity_id, command.key) != (0, "increment"):
                raise ValueError("unsupported test operation")
            value = cbor2.loads(bytes(command.value))
            if type(value) is not int:
                raise ValueError("increment requires an integer")
            increments.append(value)
        super().apply_action(joint_commands, [])
        self.count += sum(increments)

    def read_cbor_observations(self, acquired_at_wall_ns: int):
        value = cbor2.dumps(self.count)
        return [CborObservation(entity_id=0, key="count", value_length=len(value), value=value)]


@pytest.fixture
def cbor_action(command):
    def make(sample, *, with_joints=False):
        action = command(sample)
        if not with_joints:
            action.joint_commands = []
            action.joint_commands_length = 0
        value = cbor2.dumps(1)
        action.cbor_commands = [
            CborCommand(entity_id=0, key="increment", value_length=len(value), value=value)
        ]
        action.cbor_commands_length = 1
        return action

    return make


def test_cbor_stream_executes_once_while_physics_keeps_advancing(make_sim, cbor_action):
    sim, actions = make_sim(backend_type=CommandMujocoBackend, with_actions=True)
    first = sim.inspect()
    action = cbor_action(first)
    actions.publish(action)
    wait_until(lambda: sim.status()["accepted_commands"] == 1, timeout=3)
    actions.publish(action)
    wait_until(lambda: sim.status()["rejected_commands"] == 1, timeout=3)
    state = sim.inspect()
    assert wall_time_ns(state) > wall_time_ns(first)
    assert (
        cbor2.loads(next(row.value for row in state.cbor_observations if row.key == "count")) == 1
    )


@pytest.mark.parametrize("invalid", ["key", "payload", "joint", "bytes", "empty", "expired"])
def test_invalid_action_has_no_partial_effect(make_sim, cbor_action, invalid):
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
        action.duration_ns = 0
    sim.submit(action)
    wait_until(lambda: sim.status()["rejected_commands"] == 1, timeout=3)
    rejected = sim.inspect()
    assert (
        cbor2.loads(next(row.value for row in rejected.cbor_observations if row.key == "count"))
        == 0
    )
    accepted = cbor_action(rejected, with_joints=True)
    accepted.joint_commands[0].position = 0
    sim.submit(accepted)
    wait_until(lambda: sim.status()["accepted_commands"] == 1, timeout=3)
    after = sim.inspect()
    assert (
        cbor2.loads(next(row.value for row in after.cbor_observations if row.key == "count")) == 1
    )
    identity = entity_id("world/world/left_mount/cartesian_pusher/joints/slide_x")
    joint = next(joint for joint in after.joints if joint.entity_id == identity)
    assert joint.position == pytest.approx(0)


def test_incremental_delivery_preserves_independent_full_samples(make_sim):
    full, changes = Queue(), Queue()
    sim = make_sim(
        on_observations=full.put,
        on_changes=changes.put,
        publish_changes=True,
        keyframe_interval=4,
        observation_hz=100,
    )
    packets = [changes.get(timeout=3) for _ in range(12)]
    assert any(p.incremental for p in packets)
    assert sum(not p.incremental for p in packets) >= 2
    for previous, current in pairwise(packets):
        if current.incremental:
            assert current.base_sequence == previous.sequence
    for _ in range(10):
        current = full.get(timeout=3)
        assert not current.incremental
        assert "world/world/box_mount/box/box" in entity_paths(current).values()
    snapshot = sim.snapshot()
    assert not snapshot.incremental
    assert snapshot.sequence >= packets[-1].sequence


@pytest.mark.parametrize("damage", ["negative_time", "future_basis", "empty_window"])
def test_invalid_action_is_rejected_before_it_can_reserve_a_future_slot(make_sim, command, damage):
    sim = make_sim()
    action = command(sim.inspect())
    action.apply_at_ns += 5_000_000_000
    if damage == "negative_time":
        action.timestamp = timestamp(-1)
    if damage == "future_basis":
        action.timestamp = timestamp(action.apply_at_ns + 1)
    if damage == "empty_window":
        action.duration_ns = 0
    sim.submit(action)
    wait_until(lambda: sim.status()["rejected_commands"] == 1, timeout=2)
    assert sim.status()["accepted_commands"] == 0
    assert sim.status()["status"] == "running"
