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

import pytest
from typer import unstyle
from typer.testing import CliRunner

from dimos.cli.dimos import main


def test_map_lists_the_commands_of_mapping_and_unitree() -> None:
    result = CliRunner().invoke(main, ["map", "--help"])

    assert result.exit_code == 0, result.output
    help_text = unstyle(result.output)
    for command in ("rename", "pose-fill", "view", "global", "replay", "replay-marker"):
        assert f" {command} " in help_text


@pytest.mark.parametrize("command", ["global", "replay", "replay-marker"])
def test_help_explains_detached_viewer(command: str) -> None:
    result = CliRunner().invoke(main, ["map", command, "--help"], terminal_width=200)

    assert result.exit_code == 0, result.output
    assert "detached viewer" in result.output
    assert "Close the viewer window separately" in result.output
    assert "dimos stop" in result.output
