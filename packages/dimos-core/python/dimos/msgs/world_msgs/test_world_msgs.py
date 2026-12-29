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

import cbor2

from dimos.msgs.helpers import resolve_msg_type
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.WorldState import WorldState

ACQUIRED_AT_WALL_NS = 1_800_000_000_123_456_789
TIME_NS = 2_500_000_000


def sample_header(sequence: int) -> SampleHeader:
    return SampleHeader(
        clock_id="sim/go2",
        epoch=3,
        time_ns=TIME_NS,
        source_id="mujoco",
        sequence=sequence,
        frame_id="world",
    )


def world_state() -> WorldState:
    body_values = [1.0, 2.0, 0.3, 0.0, 0.0, 0.7071067811865476, 0.7071067811865476]
    body_values += [0.5, 0.0, 0.0, 0.0, 0.0, 0.25, 0.1, 0.0, -9.81, 0.0, 0.0, -0.5]
    path = cbor2.dumps("go2/base_link")
    names = ["go2/FL_hip", "go2/FL_thigh"]
    return WorldState(
        header=sample_header(sequence=42),
        acquired_at_wall_ns=ACQUIRED_AT_WALL_NS,
        model_revision="go2@1",
        incremental=True,
        base_sequence=41,
        body_ids_length=1,
        body_ids=["go2/base_link"],
        body_values_length=len(body_values),
        body_values=body_values,
        joint_truth=JointState(
            name_length=2,
            position_length=2,
            velocity_length=2,
            effort_length=2,
            header=Header(seq=0, stamp=Time(sec=2, nsec=500_000_000), frame_id=""),
            name=names,
            position=[0.1, -0.7],
            velocity=[0.0, 1.5],
            effort=[3.0, -12.0],
        ),
        cbor_observations_length=1,
        cbor_observations=[
            CborObservation(
                entity_id="go2/base_link", key="path", value_length=len(path), value=path
            )
        ],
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
                joint_names_length=2,
                values_length=2,
                header=Header(seq=0, stamp=Time(sec=2, nsec=500_000_000), frame_id=""),
                joint_names=["go2/FL_hip", "go2/FL_thigh"],
                interface_name="position",
                values=[0.1, -0.7],
            )
        ],
        cbor_commands_length=1,
        cbor_commands=[
            CborCommand(
                entity_id="go2/base_link",
                key="base_velocity",
                value_length=len(base_velocity),
                value=base_velocity,
            )
        ],
    )


def test_world_state_round_trip_keeps_every_field() -> None:
    sent = world_state()
    received = WorldState.lcm_decode(sent.lcm_encode())

    header = received.header
    assert (header.clock_id, header.epoch, header.time_ns) == ("sim/go2", 3, TIME_NS)
    assert (header.source_id, header.sequence, header.frame_id) == ("mujoco", 42, "world")
    assert received.acquired_at_wall_ns == ACQUIRED_AT_WALL_NS
    assert (received.model_revision, received.incremental, received.base_sequence) == (
        "go2@1",
        True,
        41,
    )
    assert received.body_ids == ["go2/base_link"]
    assert list(received.body_values) == sent.body_values
    joints = received.joint_truth
    assert joints.name == ["go2/FL_hip", "go2/FL_thigh"]
    assert (list(joints.position), list(joints.velocity), list(joints.effort)) == (
        [0.1, -0.7],
        [0.0, 1.5],
        [3.0, -12.0],
    )
    (observation,) = received.cbor_observations
    assert (observation.entity_id, observation.key, cbor2.loads(observation.value)) == (
        "go2/base_link",
        "path",
        "go2/base_link",
    )
    assert received.lcm_encode() == sent.lcm_encode()


def test_complete_world_state_with_nothing_in_it_round_trips() -> None:
    empty = WorldState(header=sample_header(sequence=0))
    received = WorldState.lcm_decode(empty.lcm_encode())
    assert received.incremental is False
    assert (received.body_ids, list(received.body_values), received.cbor_observations) == (
        [],
        [],
        [],
    )


def test_action_command_round_trip_keeps_every_field() -> None:
    sent = action_command()
    received = ActionCommand.lcm_decode(sent.lcm_encode())

    assert (received.header.source_id, received.header.sequence) == ("mujoco", 7)
    assert (received.based_on_time_ns, received.apply_at_ns, received.valid_until_ns) == (
        TIME_NS,
        TIME_NS + 2_000_000,
        TIME_NS + 20_000_000,
    )
    (joints,) = received.joint_commands
    assert (joints.joint_names, joints.interface_name, list(joints.values)) == (
        ["go2/FL_hip", "go2/FL_thigh"],
        "position",
        [0.1, -0.7],
    )
    (command,) = received.cbor_commands
    assert (command.entity_id, command.key, cbor2.loads(command.value)) == (
        "go2/base_link",
        "base_velocity",
        [0.4, 0.0, 0.1],
    )
    assert received.lcm_encode() == sent.lcm_encode()


def test_types_resolve_by_name_in_world_msgs() -> None:
    assert resolve_msg_type("world_msgs.WorldState") is WorldState
    assert resolve_msg_type("world_msgs.ActionCommand") is ActionCommand
    assert resolve_msg_type("common_msgs.SampleHeader") is SampleHeader
