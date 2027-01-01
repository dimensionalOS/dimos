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

"""server.json (the MCP Registry entry) agrees with dimos-agents, its PyPI README and the CLI."""

import json
import sys
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.robot.all_blueprints import all_blueprints, all_modules

# McpServer goes to this package, which requires all that the server needs.
PACKAGE = "dimos-agents"


def _server() -> Any:
    return json.loads((DIMOS_PROJECT_ROOT / "server.json").read_text())


def test_server_json_names_the_package_at_the_workspace_version() -> None:
    server = _server()
    (package,) = server["packages"]
    assert (package["registryType"], package["identifier"]) == ("pypi", PACKAGE)
    # Every package of the workspace has one version.
    project = tomllib.loads(
        (DIMOS_PROJECT_ROOT / "packages" / PACKAGE / "python" / "pyproject.toml").read_text()
    )["project"]
    assert server["version"] == package["version"] == project["version"], (
        f"Set both versions in server.json to the version of {PACKAGE}"
    )


def test_readme_proves_package_ownership() -> None:
    # The registry reads this token from the PyPI description, which is the README verbatim.
    readme = DIMOS_PROJECT_ROOT / "packages" / PACKAGE / "python" / "README.md"
    assert f"<!-- mcp-name: {_server()['name']} -->" in readme.read_text()


def test_the_package_has_a_command_of_its_name() -> None:
    # A client runs `uvx dimos-agents run mcp-server`, and uvx only runs a command that is
    # named like the package. `dimos` belongs to dimos-core.
    project = tomllib.loads(
        (DIMOS_PROJECT_ROOT / "packages" / PACKAGE / "python" / "pyproject.toml").read_text()
    )["project"]
    core = tomllib.loads(
        (DIMOS_PROJECT_ROOT / "packages/dimos-core/python/pyproject.toml").read_text()
    )["project"]
    assert project["scripts"][PACKAGE] == core["scripts"]["dimos"]


def test_server_json_run_target_exists() -> None:
    (package,) = _server()["packages"]
    command, name = (argument["value"] for argument in package["packageArguments"])
    assert command == "run"
    assert name in all_blueprints.keys() | all_modules.keys(), f"dimos run does not know {name}"
