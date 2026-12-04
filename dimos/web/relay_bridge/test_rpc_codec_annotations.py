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

"""Signatures written the way most modules write them: annotations as text,
and some types imported for type checkers only."""

from __future__ import annotations

from dataclasses import dataclass
import sys
from typing import TYPE_CHECKING

import pytest

from dimos.web.relay_bridge.rpc_codec import WireError, binder

if TYPE_CHECKING:
    from dimos.msgs.geometry_msgs.Vector3 import Vector3


@dataclass
class Waypoint:
    position: Vector3
    label: str = ""


class Rover:
    def go(
        self,
        to: Vector3,
        via: list[Waypoint] | None = None,
        extra: NoSuchType | None = None,  # type: ignore[name-defined]
    ) -> None: ...


def test_a_type_imported_for_type_checkers_only_is_resolved() -> None:
    assert "Vector3" not in vars(sys.modules[__name__])
    _, kwargs = binder(Rover.go)({"to": {"x": 1}, "via": [{"position": {"y": 2}, "label": "door"}]})
    assert type(kwargs["to"]).__name__ == "Vector3"
    assert (kwargs["to"].x, kwargs["to"].y) == (1.0, 0.0)
    assert (kwargs["via"][0].position.y, kwargs["via"][0].label) == (2.0, "door")
    with pytest.raises(WireError, match=r"via\[0\].position.x: expected a number"):
        binder(Rover.go)({"to": {}, "via": [{"position": {"x": "left"}}]})


def test_an_annotation_nothing_defines_only_fails_its_own_parameter() -> None:
    assert binder(Rover.go)({"to": {"z": 3}})[1]["to"].z == 3.0
    with pytest.raises(WireError, match="extra: its type annotation cannot be resolved"):
        binder(Rover.go)({"to": {}, "extra": 1})
