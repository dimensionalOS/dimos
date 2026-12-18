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

"""A dimos/packages blueprint is listed once, by the entry-point name people run, and answers to its registry name too."""

import os
from pathlib import Path
import time
from types import SimpleNamespace
from typing import Any

from fastapi.testclient import TestClient
import pytest

from dimos.core.run_registry import RunEntry
from dimos.robot import external_blueprints
from dimos.robot.all_blueprints import all_blueprints
from experimental.gateway import introspect
from experimental.gateway.state import State

RUN_NAME, REGISTRY_NAME = "dimos-m20.m20", "m20"
LISTED = [
    {"name": "demo", "kind": "builtin", "aliases": []},
    {"name": RUN_NAME, "kind": "builtin", "aliases": [REGISTRY_NAME]},
]


@pytest.fixture
def listed(state: State) -> list[dict[str, Any]]:
    state.listed = LISTED
    return LISTED


def test_a_registered_entry_point_blueprint_is_listed_once_with_its_registry_name_as_an_alias(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    entries = [
        SimpleNamespace(qualified_name=RUN_NAME, target=all_blueprints[REGISTRY_NAME]),
        SimpleNamespace(qualified_name="dimos-other.thing", target="dimos_other.blueprints:thing"),
    ]
    monkeypatch.setattr(external_blueprints, "list_external_blueprints", lambda: entries)
    found = introspect.blueprint_list()["blueprints"]
    names = [entry["name"] for entry in found]
    assert REGISTRY_NAME not in names and names.count(RUN_NAME) == 1
    assert {"name": RUN_NAME, "kind": "builtin", "aliases": [REGISTRY_NAME]} in found
    assert {"name": "dimos-other.thing", "kind": "external", "aliases": []} in found


def test_the_catalog_lists_it_once_with_its_aliases_and_its_annotations(
    client: TestClient, listed: list[dict[str, Any]]
) -> None:
    found = client.get("/catalog/blueprints").json()["blueprints"]
    entry = next(entry for entry in found if entry["name"] == RUN_NAME)
    assert [each["name"] for each in found].count(RUN_NAME) == 1
    assert REGISTRY_NAME not in [each["name"] for each in found]
    assert entry["aliases"] == [REGISTRY_NAME]
    # annotations.yaml names it m20; its notes land on the listed entry
    assert entry["title"] == "M20: navigation" and entry["robot"] == "m20"
    robots = client.get("/catalog/robots").json()["robots"]
    assert RUN_NAME in robots["m20"]["blueprints"]


@pytest.mark.parametrize("asked", [RUN_NAME, REGISTRY_NAME])
def test_either_name_finds_and_describes_it(
    client: TestClient,
    state: State,
    listed: list[dict[str, Any]],
    monkeypatch: pytest.MonkeyPatch,
    asked: str,
) -> None:
    read: list[list[str]] = []

    async def fake(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        read.append(args)
        if args[0] == "config":
            return {"name": args[1], "global": {}, "modules": {}}
        return {"name": args[1], "file": None, "line": None, "modules": []}

    monkeypatch.setattr(state, "introspected", fake)
    found = client.get(f"/catalog/blueprints/{asked}?fields=name,aliases,title")
    assert found.status_code == 200, found.text
    assert found.json() == {
        "name": RUN_NAME,
        "aliases": [REGISTRY_NAME],
        "title": "M20: navigation",
    }
    assert client.get(f"/catalog/blueprints/{asked}").json()["name"] == RUN_NAME
    assert client.get(f"/catalog/blueprints/{asked}/config").status_code == 200
    assert client.get(f"/catalog?blueprint={asked}").json()["blueprints"][0]["name"] == RUN_NAME
    assert read and all(args[1] == RUN_NAME for args in read)


@pytest.mark.parametrize("launched", [RUN_NAME, REGISTRY_NAME])
@pytest.mark.parametrize("asked", [RUN_NAME, REGISTRY_NAME])
def test_a_run_from_another_checkout_is_found_by_either_name(
    client: TestClient,
    state: State,
    home: Path,
    listed: list[dict[str, Any]],
    monkeypatch: pytest.MonkeyPatch,
    launched: str,
    asked: str,
) -> None:
    branch = home / "dimos_branch"
    (branch / ".venv" / "bin").mkdir(parents=True)
    (branch / "pyproject.toml").write_text('[project]\nname = "dimos"\n')
    read_from: list[Any] = []

    async def fake(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        read_from.append(source and source.checkout)
        return {"name": args[1], "file": None, "line": None, "modules": []}

    monkeypatch.setattr(state, "introspected", fake)
    RunEntry(
        run_id=f"20260101-120000-{launched}",
        pid=os.getpid(),
        blueprint=launched,
        started_at="2026-01-01T12:00:00+00:00",
        log_dir="/tmp/x",
        original_argv=[str(branch / ".venv" / "bin" / "dimos"), "run", launched],
    ).save()
    found = client.get(f"/catalog/blueprints/{asked}?fields=name,checkout")
    assert found.json() == {"name": RUN_NAME, "checkout": str(branch)}
    assert read_from == [branch]


def test_launching_by_the_alias_runs_the_listed_name(
    client: TestClient, listed: list[dict[str, Any]]
) -> None:
    started = client.post("/active/launch", json={"blueprint": REGISTRY_NAME})
    assert started.status_code == 200, started.text
    assert started.json()["blueprint"] == RUN_NAME
    deadline = time.monotonic() + 10
    while not client.get("/active").json()["running"]:
        assert time.monotonic() < deadline, "the launch never ran"
        time.sleep(0.05)
    assert client.get("/active").json()["blueprint"] == RUN_NAME
    assert f"run {RUN_NAME}" in client.get("/active").json()["launch"]["output"]
    assert client.post("/active/stop").status_code == 200
