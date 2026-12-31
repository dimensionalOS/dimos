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
import pytest

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.sim2.cbor import validate_cbor_entries
from dimos.sim2.state import entity_id, source_id, timestamp


@pytest.fixture
def prop():
    value = cbor2.dumps({"temperature_c": 21.5})
    return CborObservation(
        entity_id=entity_id("box"),
        key="thermal",
        value_length=len(value),
        value=value,
    )


def test_optional_payload_keeps_its_key_and_value(prop):
    validate_cbor_entries([prop], {entity_id("box")})
    decoded = CborObservation.lcm_decode(prop.lcm_encode())
    assert decoded.key == "thermal"
    assert cbor2.loads(bytes(decoded.value)) == {"temperature_c": 21.5}


@pytest.mark.parametrize(
    "field,value,error",
    [
        ("entity_id", entity_id("missing"), "known entity"),
        ("key", "", "property key"),
        ("value_length", 999, "byte count"),
        ("value", b"\xff", "invalid CBOR"),
        ("value", b"\x01\x02", "exactly one"),
    ],
)
def test_invalid_cbor_entry_is_rejected(prop, field, value, error):
    setattr(prop, field, value)
    if field == "value":
        prop.value_length = len(value)
    with pytest.raises(ValueError, match=error):
        validate_cbor_entries([prop], {entity_id("box")})


def test_duplicate_property_is_ambiguous(prop):
    with pytest.raises(ValueError, match="duplicate"):
        validate_cbor_entries([prop, prop], {entity_id("box")})


def test_repeated_observations_still_check_ownership_lengths_and_contents(prop):
    validate_cbor_entries([prop], {entity_id("box")})
    validate_cbor_entries([prop], {entity_id("box")})
    with pytest.raises(ValueError, match="known entity"):
        validate_cbor_entries([prop], {entity_id("other")})
    prop.value_length += 1
    with pytest.raises(ValueError, match="byte count"):
        validate_cbor_entries([prop], {entity_id("box")})
    prop.value = bytes(prop.value) + b"\x00"
    with pytest.raises(ValueError, match="exactly one"):
        validate_cbor_entries([prop], {entity_id("box")})


def test_scheduled_action_round_trips_with_joint_ids_and_cbor() -> None:
    payload = cbor2.dumps({"enabled": True})
    action = SimActions(
        timestamp=timestamp(4_000_000_000),
        source_id=source_id("controller"),
        apply_at_ns=4_100_000_000,
        duration_ns=100_000_000,
        joint_commands_length=1,
        joint_commands=[
            JointCommand(
                joint_id=entity_id("elbow"),
                position=0.5,
                velocity=math.nan,
                effort=math.nan,
                kp=math.nan,
                kd=math.nan,
            )
        ],
        cbor_commands_length=1,
        cbor_commands=[
            CborCommand(
                entity_id=entity_id("tool"), key="switch", value_length=len(payload), value=payload
            )
        ],
    )
    decoded = SimActions.lcm_decode(action.lcm_encode())
    assert decoded.source_id == action.source_id
    assert (decoded.timestamp.sec, decoded.timestamp.nsec) == (
        action.timestamp.sec,
        action.timestamp.nsec,
    )
    assert decoded.apply_at_ns == action.apply_at_ns
    assert decoded.duration_ns == action.duration_ns
    (joint,) = decoded.joint_commands
    assert joint.joint_id == entity_id("elbow") and joint.position == 0.5
    assert math.isnan(joint.velocity)
    validate_cbor_entries(decoded.cbor_commands, {entity_id("tool")})
    assert cbor2.loads(bytes(decoded.cbor_commands[0].value)) == {"enabled": True}
