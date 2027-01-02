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

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.sim2.state import entity_id
from dimos.sim2.utils.cbor import validate_cbor_entries


@pytest.fixture(params=[CborObservation, CborCommand])
def prop(request):
    value = cbor2.dumps({"temperature_c": 21.5})
    return request.param(
        entity_id=entity_id("box"),
        key="thermal",
        value_length=len(value),
        value=value,
    )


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


def test_repeated_entries_still_check_ownership_lengths_and_contents(prop):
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
