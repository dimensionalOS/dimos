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
import math
from queue import Queue

import cbor2
import pytest

from dimos.msgs.raw.control_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.geometry.poses import poses_by_id
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.utils.testing.waiting import wait_until

# The tests that send commands run the sim on its own clock: on wall time a slow machine drops sim time a command's schedule counts on.
OWN_CLOCK = {"wall_time": False}


def decided(sim, count: int) -> None:
    """Wait until the sim has accepted or rejected ``count`` commands, so a test fails on a rejection rather than hanging."""
    wait_until(
        lambda: sim.status()["accepted_commands"] + sim.status()["rejected_commands"] >= count,
        timeout=math.inf,
    )


def test_physics_advances_without_any_controller(make_sim):
    sim = make_sim()
    start = sim.inspect().header.time_ns
    wait_until(lambda: sim.status()["time_ns"] >= start + 100_000_000, timeout=math.inf)
    assert sim.status()["status"] == "running"
    assert sim.status()["accepted_commands"] == 0
    assert sim.status()["epoch"] == 0


def test_independent_controllers_in_one_burst_reach_physics(make_sim, command):
    sim, actions = make_sim(with_actions=True)
    observation = sim.inspect()
    commands = []
    for name in observation.joint_truth.name:
        if name.endswith("/slide_x"):
            action = command(observation.header, names=(name,))
            action.header.source_id = name
            commands.append(action)
    assert len(commands) == 2
    for action in commands:
        actions.publish(action)
    wait_until(lambda: sim.status()["accepted_commands"] == 2, timeout=3)
    assert sim.status()["rejected_commands"] == 0


def test_delayed_valid_action_applies_without_rewinding_or_waiting(make_sim, command):
    sim = make_sim(
        joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",), **OWN_CLOCK
    )
    sample = sim.inspect()
    wait_until(
        lambda: sim.status()["time_ns"] >= sample.header.time_ns + 100_000_000, timeout=math.inf
    )
    sim.submit(command(sample.header, positions=(0.3,)))
    decided(sim, 1)
    assert sim.status()["accepted_commands"] == 1
    wait_until(lambda: sim.inspect().joint_truth.position[0] > 0.1, timeout=math.inf)
    assert sim.status()["late_commands"] == 1
    assert sim.status()["rejected_commands"] == 0


def test_nondivisible_export_rate_has_no_rounding_drift(make_sim):
    stamps = Queue()
    # On its own clock: on wall time a slow step drops time and moves the stamps off this grid.
    make_sim(
        on_observations=lambda sample: stamps.put(sample.header.time_ns),
        observation_hz=200,
        wall_time=False,
    )
    values = [stamps.get() for _ in range(8)]
    assert all(t % 2_000_000 == 0 for t in values)
    assert [b - a for a, b in pairwise(values)] in (
        [6_000_000, 4_000_000] * 3 + [6_000_000],
        [4_000_000, 6_000_000] * 3 + [4_000_000],
    )


def test_source_limit_preserves_existing_controllers_and_replay_protection(make_sim, command):
    sim = make_sim(max_command_sources=1)
    first = command(sim.inspect().header)
    sim.submit(first)
    wait_until(lambda: sim.status()["accepted_commands"] == 1, timeout=3)
    second = command(sim.inspect().header)
    second.header.source_id = "another-controller"
    sim.submit(second)
    sim.submit(first)
    sim.submit(command(sim.inspect().header))
    wait_until(lambda: sim.status()["rejected_commands"] == 2, timeout=3)
    wait_until(lambda: sim.status()["accepted_commands"] == 2, timeout=3)


def test_wrong_clock_and_duplicate_commands_are_rejected(make_sim, command):
    sim = make_sim(**OWN_CLOCK)
    header = sim.inspect().header
    wrong = command(header)
    wrong.header.clock_id = "other-simulation"
    good = command(header)
    sim.submit(wrong)
    sim.submit(good)
    sim.submit(good)
    decided(sim, 3)
    assert sim.status()["rejected_commands"] == 2
    assert sim.status()["accepted_commands"] == 1
    assert sim.status()["error"] == ""


def test_future_action_waits_for_its_time_without_stalling_physics(make_sim, command):
    samples: Queue[WorldState] = Queue()
    # On its own clock, so a slow machine drops no sim time between the samples it checks.
    sim = make_sim(
        joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",),
        on_observations=samples.put,
        **OWN_CLOCK,
    )
    initial = sim.inspect()
    action = command(initial.header, positions=(0.3,))
    action.apply_at_ns += 500_000_000
    sim.submit(action)
    # The first sample 100 ms on in sim time, however long that took on the wall, so it is before the action is due.
    before = samples.get()
    while before.header.time_ns < initial.header.time_ns + 100_000_000:
        before = samples.get()
    assert before.header.time_ns < action.apply_at_ns
    assert before.joint_truth.position[0] == pytest.approx(0)
    decided(sim, 1)
    assert sim.status()["accepted_commands"] == 1
    assert sim.inspect().header.time_ns >= action.apply_at_ns
    wait_until(lambda: sim.inspect().joint_truth.position[0] > 0.1, timeout=math.inf)


def test_command_expiry_holds_motor_while_physics_continues(make_sim, command):
    sim = make_sim(
        joint_ids=("world/world/left_mount/cartesian_pusher/joints/slide_x",), **OWN_CLOCK
    )
    # Gains so gentle the slide is still on its way to 0.6 when the command expires, however late it arrived.
    action = command(sim.inspect().header, positions=(0.6,), kp=2.0, kd=20.0)
    sim.submit(action)
    decided(sim, 1)
    assert sim.status()["accepted_commands"] == 1
    wait_until(lambda: sim.status()["expired_targets"] == 1, timeout=math.inf)
    # Holding changes the PD target, not the joint's instantaneous velocity.
    # Observe a settled hold over a simulation-time interval, independent of RPC latency.
    wait_until(
        lambda: sim.status()["time_ns"] >= action.valid_until_ns + 1_000_000_000, timeout=math.inf
    )
    state = sim.inspect()
    assert 0 < state.joint_truth.position[0] < 0.55
    assert abs(state.joint_truth.velocity[0]) < 0.05
    wait_until(
        lambda: sim.status()["time_ns"] >= state.header.time_ns + 200_000_000, timeout=math.inf
    )
    held = sim.inspect()
    assert held.joint_truth.position == pytest.approx(state.joint_truth.position, abs=0.005)
    assert abs(held.joint_truth.velocity[0]) < 0.05
    assert sim.status()["status"] == "running"


def test_new_run_rejects_previous_commands(make_sim, command):
    first = make_sim()
    old = command(first.inspect().header)
    first.stop()
    second = make_sim()
    assert second.inspect().header.clock_id != old.header.clock_id
    second.submit(old)
    wait_until(lambda: second.status()["rejected_commands"] == 1, timeout=math.inf)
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


def test_placement_reaches_observers_without_a_controller(make_sim) -> None:
    samples: Queue[WorldState] = Queue()
    sim = make_sim(on_observations=samples.put, observation_hz=50)
    box = "world/world/box_mount/box/box"
    before = samples.get()
    assert poses_by_id(before)[box].position.x != pytest.approx(0.2)
    placed = sim.place(box, (0.2, 0.2, 0.4, 0, 0, 0, 1))
    # Older samples may still be in transit. Check the first acquisition after
    # the RPC, including any physics steps between the RPC and the next sample.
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
        return [
            CborObservation(
                entity_id="world/world/box_mount/box/box",
                key="thermal",
                value_length=len(value),
                value=value,
            )
        ]


def test_complete_state_replaces_extensions_and_keeps_one_acquisition(make_sim, command):
    sim = make_sim(backend_type=ExtendedMujocoBackend, observation_hz=50, **OWN_CLOCK)
    first = sim.inspect()
    assert isinstance(first, WorldState)
    assert cbor2.loads(bytes(first.cbor_observations[0].value)) == {"temperature_c": 21.5}
    sim.submit(command(first.header))
    decided(sim, 1)
    assert sim.status()["accepted_commands"] == 1
    wait_until(lambda: sim.inspect().cbor_observations_length == 0, timeout=math.inf)
    second = sim.inspect()
    assert second.cbor_observations == []
    assert second.acquired_at_wall_ns > 0
    assert second.model_revision == first.model_revision
    stamp = second.joint_truth.header.stamp
    assert stamp.sec * 10**9 + stamp.nsec == second.header.time_ns
    assert second.body_ids == first.body_ids
    joints = second.joint_truth
    q = joints.position[joints.name.index("world/world/left_mount/cartesian_pusher/joints/slide_x")]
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
        return [
            CborObservation(entity_id="world", key="count", value_length=len(value), value=value)
        ]


@pytest.fixture
def cbor_action(command):
    def make(header, *, with_joints=False):
        action = command(header)
        if not with_joints:
            action.joint_commands = []
            action.joint_commands_length = 0
        value = cbor2.dumps(1)
        action.cbor_commands = [
            CborCommand(entity_id="world", key="increment", value_length=len(value), value=value)
        ]
        action.cbor_commands_length = 1
        return action

    return make


def test_cbor_stream_executes_once_while_physics_keeps_advancing(make_sim, cbor_action):
    sim, actions = make_sim(backend_type=CommandMujocoBackend, with_actions=True, **OWN_CLOCK)
    first = sim.inspect()
    action = cbor_action(first.header)
    actions.publish(action)
    decided(sim, 1)
    assert sim.status()["accepted_commands"] == 1
    actions.publish(action)
    decided(sim, 2)
    assert sim.status()["rejected_commands"] == 1
    state = sim.inspect()
    assert state.header.time_ns > first.header.time_ns
    assert cbor2.loads(bytes(state.cbor_observations[0].value)) == 1


@pytest.mark.parametrize("invalid", ["key", "payload", "joint", "bytes", "empty", "expired"])
def test_invalid_action_has_no_partial_effect(make_sim, cbor_action, invalid):
    sim = make_sim(backend_type=CommandMujocoBackend, **OWN_CLOCK)
    action = cbor_action(sim.inspect().header, with_joints=True)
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
    decided(sim, 1)
    assert sim.status()["rejected_commands"] == 1
    rejected = sim.inspect()
    assert cbor2.loads(bytes(rejected.cbor_observations[0].value)) == 0
    accepted = cbor_action(rejected.header, with_joints=True)
    accepted.joint_commands[0].values[0] = 0
    sim.submit(accepted)
    decided(sim, 2)
    assert sim.status()["accepted_commands"] == 1
    after = sim.inspect()
    assert cbor2.loads(bytes(after.cbor_observations[0].value)) == 1
    joints = after.joint_truth
    assert joints.position[
        joints.name.index("world/world/left_mount/cartesian_pusher/joints/slide_x")
    ] == pytest.approx(0)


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
        assert not current.incremental and "world/world/box_mount/box/box" in current.body_ids
    snapshot = sim.snapshot()
    assert not snapshot.incremental
    assert snapshot.header.sequence >= packets[-1].header.sequence


@pytest.mark.parametrize(
    "damage", ["missing_source", "negative_time", "missing_basis", "empty_window"]
)
def test_invalid_action_is_rejected_before_it_can_reserve_a_future_slot(make_sim, command, damage):
    sim = make_sim()
    action = command(sim.inspect().header)
    action.apply_at_ns += 5_000_000_000
    action.valid_until_ns += 5_000_000_000
    if damage == "missing_source":
        action.header.source_id = ""
    if damage == "negative_time":
        action.header.time_ns = -1
    if damage == "missing_basis":
        action.based_on_time_ns = -1
    if damage == "empty_window":
        action.valid_until_ns = action.apply_at_ns
    sim.submit(action)
    wait_until(lambda: sim.status()["rejected_commands"] == 1, timeout=math.inf)
    assert sim.status()["accepted_commands"] == 0
    assert sim.status()["status"] == "running"
