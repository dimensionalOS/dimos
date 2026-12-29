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

import math

import cbor2

from dimos.msgs.helpers import resolve_msg_type
from dimos.msgs.raw.world_msgs.CborKeyValue import CborKeyValue
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldAction import WorldAction as LCMWorldAction
from dimos.msgs.world_msgs.WorldAction import WorldAction

TS_NS = 1_800_000_000_123_456_789


def action() -> WorldAction:
    base_velocity = cbor2.dumps([0.4, 0.0, 0.1])
    return WorldAction(
        ts_ns=TS_NS,
        frame=42,
        joint_commands=[
            JointCommand(entity_id=8, position=0.4, velocity=0.0, effort=1.5, kp=30.0, kd=0.5),
            JointCommand(
                entity_id=9,
                position=math.nan,
                velocity=math.nan,
                effort=2.0,
                kp=math.nan,
                kd=math.nan,
            ),
        ],
        cbor_key_value_commands=[
            CborKeyValue(
                entity_id=7,
                key="base_velocity",
                value_length=len(base_velocity),
                value=base_velocity,
            )
        ],
    )


def test_round_trip_keeps_every_field() -> None:
    sent = action()
    received = WorldAction.lcm_decode(sent.lcm_encode())

    assert isinstance(received, WorldAction)
    assert (received.ts_ns, received.frame) == (TS_NS, 42)
    motor, effort_only = received.joint_commands
    assert (motor.entity_id, motor.position, motor.velocity, motor.effort, motor.kp, motor.kd) == (
        8,
        0.4,
        0.0,
        1.5,
        30.0,
        0.5,
    )
    assert effort_only.entity_id == 9 and effort_only.effort == 2.0
    assert all(
        math.isnan(value)
        for value in (effort_only.position, effort_only.velocity, effort_only.kp, effort_only.kd)
    )
    (command,) = received.cbor_key_value_commands
    assert (command.entity_id, command.key, cbor2.loads(command.value)) == (
        7,
        "base_velocity",
        [0.4, 0.0, 0.1],
    )
    assert received.lcm_encode() == sent.lcm_encode()


def test_empty_action_round_trips() -> None:
    received = WorldAction.lcm_decode(WorldAction(ts_ns=TS_NS, frame=3).lcm_encode())
    assert (received.ts_ns, received.frame) == (TS_NS, 3)
    assert received.joint_commands == [] and received.cbor_key_value_commands == []


def test_wire_matches_the_generated_type() -> None:
    sent = action()
    assert LCMWorldAction.lcm_decode(sent.lcm_encode()).lcm_encode() == sent.lcm_encode()
    assert resolve_msg_type("world_msgs.WorldAction") is WorldAction


def test_lists_edited_after_construction_encode_what_they_hold() -> None:
    message = WorldAction(ts_ns=TS_NS, frame=1)
    extra = action()
    message.joint_commands.extend(extra.joint_commands)
    received = WorldAction.lcm_decode(message.lcm_encode())
    assert len(received.joint_commands) == len(extra.joint_commands)
    message.joint_commands.clear()
    assert WorldAction.lcm_decode(message.lcm_encode()).joint_commands == []
