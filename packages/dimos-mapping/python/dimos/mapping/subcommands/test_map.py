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

from typer.testing import CliRunner

from dimos.mapping.subcommands.map import app


def test_help_explains_detached_viewer() -> None:
    result = CliRunner().invoke(app, ["view", "--help"], terminal_width=200)

    assert result.exit_code == 0, result.output
    assert "detached viewer" in result.output
    assert "Close the viewer window separately" in result.output
    assert "dimos stop" in result.output
