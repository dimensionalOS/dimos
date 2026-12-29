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

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.helpers import resolve_msg_type
from dimos.msgs.raw.geometry_msgs.Accel import Accel
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.CborKeyValue import CborKeyValue
from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldObservations import (
    WorldObservations as LCMWorldObservations,
)
from dimos.msgs.world_msgs.WorldObservations import WorldObservations

TS_NS = 1_800_000_000_123_456_789


def full_update() -> WorldObservations:
    return WorldObservations(
        ts_ns=TS_NS,
        frame=42,
        cbor_key_values=[
            CborKeyValue(
                entity_id=7,
                key="path",
                value_length=len(path := cbor2.dumps("go2/base_link")),
                value=path,
            ),
            CborKeyValue(
                entity_id=0,
                key="gravity",
                value_length=len(gravity := cbor2.dumps([0.0, 0.0, -9.81])),
                value=gravity,
            ),
        ],
        body_states=[
            BodyState(
                entity_id=7,
                pose=Pose(1.0, 2.0, 0.3, 0.0, 0.0, 0.7071067811865476, 0.7071067811865476),
                velocity=Twist(Vector3(0.5, 0.0, 0.0), Vector3(0.0, 0.0, 0.25)),
                acceleration=Accel(linear=Vector3(0.1, 0.0, 0.0), angular=Vector3(0.0, 0.0, -0.5)),
            )
        ],
        joint_states=[JointState(entity_id=8, position=0.4, velocity=-1.5, effort=12.0)],
    )


def test_round_trip_keeps_every_field() -> None:
    sent = full_update()
    received = WorldObservations.lcm_decode(sent.lcm_encode())

    assert isinstance(received, WorldObservations)
    assert received.ts_ns == TS_NS
    assert received.frame == 42
    assert [(kv.entity_id, kv.key, cbor2.loads(kv.value)) for kv in received.cbor_key_values] == [
        (7, "path", "go2/base_link"),
        (0, "gravity", [0.0, 0.0, -9.81]),
    ]
    (body,) = received.body_states
    assert body.entity_id == 7
    assert (body.pose.position.x, body.pose.position.y, body.pose.position.z) == (1.0, 2.0, 0.3)
    assert body.pose.orientation.z == body.pose.orientation.w == 0.7071067811865476
    assert (body.velocity.linear.x, body.velocity.angular.z) == (0.5, 0.25)
    assert (body.acceleration.linear.x, body.acceleration.angular.z) == (0.1, -0.5)
    (joint,) = received.joint_states
    assert (joint.entity_id, joint.position, joint.velocity, joint.effort) == (8, 0.4, -1.5, 12.0)
    assert received.lcm_encode() == sent.lcm_encode()


def test_partial_update_round_trips_with_only_its_entities() -> None:
    partial = WorldObservations(
        ts_ns=TS_NS, frame=43, joint_states=[JointState(entity_id=8, position=0.5)]
    )
    received = WorldObservations.lcm_decode(partial.lcm_encode())

    assert received.cbor_key_values == [] and received.body_states == []
    assert [joint.entity_id for joint in received.joint_states] == [8]


def test_wire_matches_the_generated_type() -> None:
    sent = full_update()
    generated = LCMWorldObservations.lcm_decode(sent.lcm_encode())
    assert generated.lcm_encode() == sent.lcm_encode()
    assert resolve_msg_type("world_msgs.WorldObservations") is WorldObservations


def test_ts_is_seconds_and_ts_ns_is_exact() -> None:
    observations = WorldObservations(ts_ns=TS_NS)
    assert (observations.timestamp.sec, observations.timestamp.nsec) == (1_800_000_000, 123_456_789)
    assert observations.ts == TS_NS / 1e9


def test_lists_edited_after_construction_encode_what_they_hold() -> None:
    message = WorldObservations(ts_ns=TS_NS, frame=1)
    extra = full_update()
    message.cbor_key_values.extend(extra.cbor_key_values)
    received = WorldObservations.lcm_decode(message.lcm_encode())
    assert len(received.cbor_key_values) == len(extra.cbor_key_values)
    message.cbor_key_values.clear()
    assert WorldObservations.lcm_decode(message.lcm_encode()).cbor_key_values == []
