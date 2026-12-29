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

import hashlib

import cbor2

from dimos.msgs.helpers import resolve_msg_type
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState

ACQUIRED_AT_WALL_NS = 1_800_000_000_123_456_789
TIME_NS = 2_500_000_000
WORLD, BASE, HIP, THIGH = 0, 7, 8, 9


def first_8_bytes_of_sha256(data: bytes) -> int:
    return int.from_bytes(hashlib.sha256(data).digest()[:8], "big", signed=True)


SOURCE_ID = first_8_bytes_of_sha256(b"mujoco")
CLOCK_ID = -0x1234_5678_9ABC_DEF0
MODEL_REVISION = first_8_bytes_of_sha256(b"<mujoco model='go2'/>")


def sample_header(sequence: int, frame_id: str = "") -> SampleHeader:
    return SampleHeader(
        time_ns=TIME_NS,
        clock_id=CLOCK_ID,
        epoch=3,
        source_id=SOURCE_ID,
        sequence=sequence,
        frame_id=frame_id,
    )


def observation(entity_id: int, key: str, value: object) -> CborObservation:
    encoded = cbor2.dumps(value)
    return CborObservation(entity_id=entity_id, key=key, value_length=len(encoded), value=encoded)


def complete_world_state() -> WorldState:
    body_values = [1.0, 2.0, 0.3, 0.0, 0.0, 0.7071067811865476, 0.7071067811865476]
    body_values += [0.5, 0.0, 0.0, 0.0, 0.0, 0.25, 0.1, 0.0, 0.0, 0.0, 0.0, -0.5]
    joint_values = [0.1, 0.0, 3.0, -0.7, 1.5, -12.0]
    names = [observation(BASE, "path", "go2/base_link"), observation(HIP, "path", "go2/FL_hip")]
    names += [
        observation(THIGH, "path", "go2/FL_thigh"),
        observation(WORLD, "gravity", [0.0, 0.0, -9.81]),
    ]
    return WorldState(
        header=sample_header(sequence=42),
        acquired_at_wall_ns=ACQUIRED_AT_WALL_NS,
        model_revision=MODEL_REVISION,
        incremental=False,
        base_sequence=0,
        body_ids_length=1,
        body_ids=[BASE],
        body_values_length=len(body_values),
        body_values=body_values,
        joint_ids_length=2,
        joint_ids=[HIP, THIGH],
        joint_values_length=len(joint_values),
        joint_values=joint_values,
        cbor_observations_length=len(names),
        cbor_observations=names,
    )


def action_command() -> ActionCommand:
    base_velocity = cbor2.dumps([0.4, 0.0, 0.1])
    return ActionCommand(
        header=sample_header(sequence=7),
        based_on_time_ns=TIME_NS,
        apply_at_ns=TIME_NS + 2_000_000,
        valid_until_ns=TIME_NS + 20_000_000,
        joint_commands_length=1,
        joint_commands=[
            JointCommand(
                interface_name="position",
                joint_ids_length=2,
                joint_ids=[HIP, THIGH],
                values_length=2,
                values=[0.1, -0.7],
            )
        ],
        cbor_commands_length=1,
        cbor_commands=[
            CborCommand(
                entity_id=BASE,
                key="base_velocity",
                value_length=len(base_velocity),
                value=base_velocity,
            )
        ],
    )


def test_complete_world_state_round_trips_with_ids_and_names() -> None:
    sent = complete_world_state()
    received = WorldState.lcm_decode(sent.lcm_encode())

    header = received.header
    assert (header.time_ns, header.clock_id, header.epoch) == (TIME_NS, CLOCK_ID, 3)
    assert (header.source_id, header.sequence, header.frame_id) == (SOURCE_ID, 42, "")
    assert received.acquired_at_wall_ns == ACQUIRED_AT_WALL_NS
    assert (received.model_revision, received.incremental, received.base_sequence) == (
        MODEL_REVISION,
        False,
        0,
    )
    assert list(received.body_ids) == [BASE]
    assert list(received.body_values) == sent.body_values
    assert list(received.joint_ids) == [HIP, THIGH]
    assert list(received.joint_values) == sent.joint_values
    names = {
        o.entity_id: cbor2.loads(o.value) for o in received.cbor_observations if o.key == "path"
    }
    assert names == {BASE: "go2/base_link", HIP: "go2/FL_hip", THIGH: "go2/FL_thigh"}
    (gravity,) = [o for o in received.cbor_observations if o.entity_id == WORLD]
    assert (gravity.key, cbor2.loads(gravity.value)) == ("gravity", [0.0, 0.0, -9.81])
    assert received.lcm_encode() == sent.lcm_encode()


def test_incremental_world_state_with_one_joint_round_trips() -> None:
    change = WorldState(
        header=sample_header(sequence=43),
        incremental=True,
        base_sequence=42,
        joint_ids_length=1,
        joint_ids=[THIGH],
        joint_values_length=3,
        joint_values=[-0.6, 1.4, -11.0],
    )
    received = WorldState.lcm_decode(change.lcm_encode())
    assert (received.incremental, received.base_sequence) == (True, 42)
    assert (list(received.body_ids), received.cbor_observations) == ([], [])
    assert (list(received.joint_ids), list(received.joint_values)) == ([THIGH], [-0.6, 1.4, -11.0])


def test_action_command_round_trips_with_ids() -> None:
    sent = action_command()
    received = ActionCommand.lcm_decode(sent.lcm_encode())

    assert (received.header.source_id, received.header.sequence) == (SOURCE_ID, 7)
    assert (received.based_on_time_ns, received.apply_at_ns, received.valid_until_ns) == (
        TIME_NS,
        TIME_NS + 2_000_000,
        TIME_NS + 20_000_000,
    )
    (joints,) = received.joint_commands
    assert (joints.interface_name, list(joints.joint_ids), list(joints.values)) == (
        "position",
        [HIP, THIGH],
        [0.1, -0.7],
    )
    (command,) = received.cbor_commands
    assert (command.entity_id, command.key, cbor2.loads(command.value)) == (
        BASE,
        "base_velocity",
        [0.4, 0.0, 0.1],
    )
    assert received.lcm_encode() == sent.lcm_encode()


def test_types_resolve_by_name() -> None:
    assert resolve_msg_type("world_msgs.WorldState") is WorldState
    assert resolve_msg_type("world_msgs.ActionCommand") is ActionCommand
    assert resolve_msg_type("common_msgs.SampleHeader") is SampleHeader
