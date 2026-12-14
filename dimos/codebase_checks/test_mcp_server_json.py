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

"""server.json (the MCP Registry entry) agrees with pyproject.toml, the PyPI README and the CLI."""

import json
import sys
from typing import Any

from packaging.requirements import Requirement
from packaging.version import Version

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.robot.all_blueprints import all_blueprints, all_modules


def _server() -> Any:
    return json.loads((DIMOS_PROJECT_ROOT / "server.json").read_text())


def _project() -> Any:
    return tomllib.loads((DIMOS_PROJECT_ROOT / "pyproject.toml").read_text())["project"]


def test_server_json_matches_pyproject() -> None:
    server, project = _server(), _project()
    if "Private :: Do Not Upload" in project["classifiers"]:
        # dimos is not released anymore, so server.json keeps its last release on PyPI.
        assert Version(server["version"]) < Version(project["version"]), (
            "server.json names the last release of dimos on PyPI"
        )
    else:
        assert server["version"] == project["version"], "Set version in server.json to the release"
    (package,) = server["packages"]
    assert (package["registryType"], package["identifier"], package["version"]) == (
        "pypi",
        project["name"],
        server["version"],
    ), "Point the package in server.json at the PyPI release"
    (requirement,) = [
        Requirement(argument["value"])
        for argument in package["runtimeArguments"]
        if argument.get("name") == "--with"
    ]
    # McpServer serves HTTP with the web extra, and Module._build_skills imports langchain-core
    # (agents extra) for its skills, so with the web extra alone the server exits at startup.
    assert requirement.name == project["name"], "--with must name this package"
    assert {"web", "agents"} <= requirement.extras <= project["optional-dependencies"].keys(), (
        "--with needs the web and agents extras, and only extras pyproject.toml declares"
    )


def test_readme_proves_package_ownership() -> None:
    # The registry reads this token from the PyPI description, which is the readme verbatim.
    readme = (DIMOS_PROJECT_ROOT / _project()["readme"]["file"]).read_text()
    assert f"<!-- mcp-name: {_server()['name']} -->" in readme


def test_server_json_run_target_exists() -> None:
    (package,) = _server()["packages"]
    command, name = (argument["value"] for argument in package["packageArguments"])
    assert command == "run"
    assert name in all_blueprints.keys() | all_modules.keys(), f"dimos run does not know {name}"
