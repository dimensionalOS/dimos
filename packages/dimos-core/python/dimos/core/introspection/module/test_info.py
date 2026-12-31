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

from __future__ import annotations

from enum import Enum
from typing import Annotated, Literal

from dimos.core.introspection.module.info import ChoicesFrom, describe_parameters


class Mode(str, Enum):
    WALK = "walk"
    IDLE = "idle"


def modes(mode: Mode | None, source: Literal["left", "right"] = "left") -> None:
    raise AssertionError("Introspection must not execute commands")


def clip(name: Annotated[str, ChoicesFrom("list_clips")], enabled: bool | None = None) -> None:
    raise AssertionError("Introspection must not execute commands")


def test_resolves_postponed_enum_literal_and_nullable_choices():
    params = describe_parameters(modes)
    assert params[0]["choices"] == ["walk", "idle", None]
    assert params[0]["required"] is True
    assert params[1] == {
        "name": "source",
        "type": "Literal['left', 'right']",
        "default": "'left'",
        "required": False,
        "choices": ["left", "right"],
    }


def test_dynamic_choices_report_provider_without_calling_it():
    params = describe_parameters(clip)
    assert params[0] == {
        "name": "name",
        "type": "str",
        "default": None,
        "required": True,
        "choices": None,
        "choices_from": "list_clips",
    }
    assert params[1]["type"] == "bool | None"
    assert params[1]["choices"] == [True, False, None]
    assert params[1]["default"] == "None"


def test_open_union_is_not_misrepresented_as_finite_choices():
    def command(mode: Literal["auto"] | int) -> None:
        raise AssertionError("Not called")

    assert describe_parameters(command)[0]["choices"] is None
