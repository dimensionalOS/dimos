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

from pathlib import Path

import pytest

pytest.importorskip("dimos.registry.perception", reason="dimos-perception is not installed")

from dimos.simulation.scenes.author_tools import list_tools


def test_catalog_names_the_imports_for_measuring_and_authoring() -> None:
    tools = {tool["name"]: tool for tool in list_tools()}

    assert tools["footprint"]["module"] == "dimos.perception.survey.measure"
    assert tools["open_container"]["module"] == "dimos.simulation.scenes.author"
    assert "resolution_m: float" in tools["parallel_faces"]["signature"]
    assert "radius" in tools["round_profile"]["description"]


def test_catalog_reads_workspace_functions_without_running_scripts(tmp_path: Path) -> None:
    helpers = tmp_path / "tools"
    helpers.mkdir()
    module = helpers / "rack.py"
    module.write_text('''
raise RuntimeError("Discovery ran the module")

def _hidden():
    """Private."""

def undocumented():
    pass

def rails(width: float, *, count: int = 2) -> list[float]:
    """Measure the rail centers in metres."""
    def inner():
        """Nested."""
''')

    local = [tool for tool in list_tools(tmp_path) if tool["category"] == "local"]

    assert local == [
        {
            "category": "local",
            "module": "tools.rack",
            "name": "rails",
            "signature": "(width: float, *, count: int=2) -> list[float]",
            "description": "Measure the rail centers in metres.",
            "source": str(module.resolve()),
        }
    ]
