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

"""What bin/set-version writes into the pyproject.toml of a member."""

from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT

_loader = SourceFileLoader("set_version", str(DIMOS_PROJECT_ROOT / "bin" / "set-version"))
_spec = spec_from_loader(_loader.name, _loader)
assert _spec is not None
set_version = module_from_spec(_spec)
_loader.exec_module(set_version)

BEFORE = """\
[project]
name = "dimos-mapping"
version = "0.1.0"
dependencies = [
    "dimos-core[usd,xacro]==0.1.0", # a comment
    "dimos-cdrgen==0.1.0",
    "numpy==0.1.0; python_version < '3.11'",
]

[project.optional-dependencies]
mesh = [
    "dimos-mapping[cuda]==0.1.0; sys_platform == 'linux'",
]

[tool.example]
version = "0.1.0"
"""
AFTER = """\
[project]
name = "dimos-mapping"
version = "0.2.0rc1"
dependencies = [
    "dimos-core[usd,xacro]==0.2.0rc1", # a comment
    "dimos-cdrgen==0.1.0",
    "numpy==0.1.0; python_version < '3.11'",
]

[project.optional-dependencies]
mesh = [
    "dimos-mapping[cuda]==0.2.0rc1; sys_platform == 'linux'",
]

[tool.example]
version = "0.1.0"
"""


def test_only_the_version_and_the_pins_on_members_change() -> None:
    members = {"dimos-core", "dimos-mapping"}
    assert set_version.set_project(BEFORE, members, "0.2.0rc1") == AFTER


@pytest.mark.parametrize("version", ["0.1.1", "0.2.0rc1", "0.0.16.post1", "1.0.0a2.dev3"])
def test_a_version_in_its_normal_form_is_taken(version: str) -> None:
    assert set_version.NORMAL.fullmatch(version)


@pytest.mark.parametrize("version", ["0.2.0-rc.1", "v0.2.0", "0.2.0RC1", "0.2.0.rc1", "0.02.0", ""])
def test_another_spelling_is_refused(version: str) -> None:
    assert not set_version.NORMAL.fullmatch(version)
