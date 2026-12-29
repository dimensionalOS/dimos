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
import pytest

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.sim2.cbor import validate_cbor_entries
from dimos.sim2.state import hashed_id

BOX, OTHER, ELBOW, TOOL = 4, 5, 6, 7


@pytest.fixture
def prop():
    value = cbor2.dumps({"temperature_c": 21.5})
    return CborObservation(
        entity_id=BOX,
        key="thermal",
        value_length=len(value),
        value=value,
    )


def test_optional_payload_keeps_its_key_and_value(prop):
    validate_cbor_entries([prop], {BOX})
    decoded = CborObservation.lcm_decode(prop.lcm_encode())
    assert decoded.key == "thermal"
    assert cbor2.loads(bytes(decoded.value)) == {"temperature_c": 21.5}


@pytest.mark.parametrize(
    "field,value,error",
    [
        ("entity_id", OTHER, "known entity"),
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
        validate_cbor_entries([prop], {BOX})


def test_duplicate_property_is_ambiguous(prop):
    with pytest.raises(ValueError, match="duplicate"):
        validate_cbor_entries([prop, prop], {BOX})


def test_repeated_observations_still_check_ownership_lengths_and_contents(prop):
    validate_cbor_entries([prop], {BOX})
    validate_cbor_entries([prop], {BOX})
    with pytest.raises(ValueError, match="known entity"):
        validate_cbor_entries([prop], {OTHER})
    prop.value_length += 1
    with pytest.raises(ValueError, match="byte count"):
        validate_cbor_entries([prop], {BOX})
    prop.value = bytes(prop.value) + b"\x00"
    with pytest.raises(ValueError, match="exactly one"):
        validate_cbor_entries([prop], {BOX})


def test_scheduled_action_round_trips_with_joint_ids_and_cbor() -> None:
    payload = cbor2.dumps({"enabled": True})
    action = ActionCommand(
        header=SampleHeader(
            clock_id=hashed_id("sim"), source_id=hashed_id("controller"), epoch=2, sequence=3
        ),
        based_on_time_ns=4_000_000_000,
        apply_at_ns=4_100_000_000,
        valid_until_ns=4_200_000_000,
        joint_commands_length=1,
        joint_commands=[
            JointCommand(
                interface_name="position",
                joint_ids_length=1,
                joint_ids=[ELBOW],
                values_length=1,
                values=[0.5],
            )
        ],
        cbor_commands_length=1,
        cbor_commands=[
            CborCommand(entity_id=TOOL, key="switch", value_length=len(payload), value=payload)
        ],
    )
    decoded = ActionCommand.lcm_decode(action.lcm_encode())
    assert decoded.header.epoch == 2
    assert decoded.based_on_time_ns == action.based_on_time_ns
    assert decoded.apply_at_ns == action.apply_at_ns
    assert decoded.valid_until_ns == action.valid_until_ns
    (joint,) = decoded.joint_commands
    assert joint.joint_ids[0] == ELBOW and joint.interface_name == "position"
    assert joint.values[0] == 0.5
    validate_cbor_entries(decoded.cbor_commands, {TOOL})
    assert cbor2.loads(bytes(decoded.cbor_commands[0].value)) == {"enabled": True}
