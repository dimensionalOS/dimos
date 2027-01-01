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

"""Shared envelope validation for CBOR properties and backend-defined commands."""

from collections.abc import Hashable, Sequence
from dataclasses import dataclass
from functools import lru_cache
from io import BytesIO

import cbor2

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation


@dataclass(frozen=True)
class NamedCbor:
    """A CBOR property or command addressed by entity path ("world" for the world), as a physics backend reads and takes them."""

    entity_id: str
    key: str
    value: bytes

    @property
    def value_length(self) -> int:
        return len(self.value)


class RememberedObservations:
    """The last ``count`` valid CBOR observations of at most ``max_bytes``: observations repeat at the physics rate (commands never), so a repeated one is not decoded again."""

    def __init__(self, count: int, max_bytes: int) -> None:
        self.max_bytes = max_bytes
        self.validate = lru_cache(maxsize=count)(_validate_payload)


def validate_cbor_entries(
    entries: Sequence[CborObservation | CborCommand],
    entity_ids: set[Hashable],
    remembered: RememberedObservations | None = None,
) -> None:
    """Reject ambiguous addressing or malformed CBOR; payload semantics belong to the addressed key."""
    seen: set[tuple[Hashable, str]] = set()
    for prop in entries:
        identity = (prop.entity_id, prop.key)
        if prop.entity_id not in entity_ids or not prop.key:
            raise ValueError("CBOR entry requires a known entity, property key")
        if identity in seen:
            raise ValueError("duplicate entity/key in CBOR entries")
        seen.add(identity)
        if prop.value_length != len(prop.value):
            raise ValueError("CBOR byte count mismatch")
        raw = bytes(prop.value)
        if (
            remembered is not None
            and isinstance(prop, CborObservation)
            and len(raw) <= remembered.max_bytes
        ):
            remembered.validate(raw)
        else:
            _validate_payload(raw)


def _validate_payload(raw: bytes) -> None:
    payload = BytesIO(raw)
    try:
        cbor2.CBORDecoder(payload).decode()
    except cbor2.CBORDecodeError as error:
        raise ValueError("invalid CBOR") from error
    if payload.read(1):
        raise ValueError("CBOR entry must contain exactly one CBOR value")
