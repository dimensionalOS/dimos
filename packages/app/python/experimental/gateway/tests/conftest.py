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

from collections.abc import Iterator
from contextlib import suppress
import json
import os
from pathlib import Path
import signal
import sys
from typing import Any
from unittest.mock import AsyncMock

from fastapi.testclient import TestClient
import pytest
from pytest_mock import MockerFixture

from dimos.core import run_registry
from experimental.gateway import events, introspect, launches, logs, shared_config, store
from experimental.gateway.app import create_app
from experimental.gateway.state import State, new_state

FAKE_DIMOS = """#!{python}
import datetime, json, os, pathlib, sys, time
from dimos.core.coordination.process_lifecycle import process_identity
print("args", *sys.argv[1:], flush=True)
print("secret", os.environ.get("AGENT__API_KEY"), flush=True)
print("dtop", os.environ.get("DTOP"), flush=True)
print("gossip", os.environ.get("ZENOH_GOSSIP"), flush=True)
if "fail" in sys.argv:
    print("ValueError: no robot answered", flush=True)
    sys.exit(1)
if "slow" in sys.argv:
    # a startup that never gets as far as registering
    time.sleep(60)
    sys.exit(0)
# registers like `dimos run` does, under the id it picks itself
blueprint = sys.argv[sys.argv.index("run") + 1]
run_id = time.strftime("%Y%m%d-%H%M%S-") + blueprint + "-" + str(os.getpid())
registry = pathlib.Path(os.environ["FAKE_REGISTRY_DIR"])
registry.mkdir(parents=True, exist_ok=True)
started_at = datetime.datetime.now(datetime.timezone.utc).isoformat()
entry = dict(run_id=run_id, pid=os.getpid(), pid_identity=process_identity(os.getpid()),
             blueprint=blueprint, started_at=started_at, log_dir="/tmp")
# atomically, like RunEntry.save: the gateway's polling deletes an entry it reads half written
(registry / (run_id + ".tmp")).write_text(json.dumps(entry))
(registry / (run_id + ".tmp")).replace(registry / (run_id + ".json"))
time.sleep(60)
"""


@pytest.fixture
def home(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    monkeypatch.setattr(store, "STATE_DIR", tmp_path / "state")
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "state" / "runs")
    monkeypatch.setenv("FAKE_REGISTRY_DIR", str(tmp_path / "state" / "runs"))
    monkeypatch.setattr(logs, "LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr(launches, "LOG_DIR", tmp_path / "logs")
    # no ~/.dimos/config.yaml of the machine running the tests
    monkeypatch.setenv("DIMOS_APP", json.dumps({"home": str(tmp_path / "dimos_home")}))
    shared_config.shared_config.cache_clear()
    # nor its DTOP or ZENOH_GOSSIP, which a launch passes on as it does the rest of the environment
    monkeypatch.delenv("DTOP", raising=False)
    monkeypatch.delenv("ZENOH_GOSSIP", raising=False)
    # nor a git repo the temp dir happens to be inside
    monkeypatch.setenv("GIT_CEILING_DIRECTORIES", str(tmp_path))
    return tmp_path


@pytest.fixture
def checkout(home: Path) -> Path:
    root = home / "dimos"
    (root / ".venv" / "bin").mkdir(parents=True)
    (root / "pyproject.toml").write_text('[project]\nname = "dimos"\nversion = "0.0.14"\n')
    program = root / ".venv" / "bin" / "dimos"
    program.write_text(FAKE_DIMOS.format(python=sys.executable))
    program.chmod(0o755)
    return root


@pytest.fixture
def split_checkout(checkout: Path) -> Path:
    """The checkout in the layout with packages: a workspace root without extras, the application below packages/."""
    projects = {
        "": '[project]\nname = "workspace"\nversion = "0"\ndependencies = ["app"]\n'
        '[tool.uv.workspace]\nmembers = ["packages/*/python"]\n',
        "packages/app/python": '[project]\nname = "app"\nversion = "0.1.0"\n'
        '[project.optional-dependencies]\nspot = ["bosdyn-client>=4"]\nyolo = ["dimos-models[yolo]==2"]\n',
        "packages/dimos-core/python": '[project]\nname = "dimos-core"\nversion = "2"\n',
        "packages/dimos-models/python": '[project]\nname = "dimos-models"\nversion = "2"\n'
        '[project.optional-dependencies]\nyolo = ["ultralytics>=8"]\n',
    }
    for folder, project in projects.items():
        (checkout / folder).mkdir(parents=True, exist_ok=True)
        (checkout / folder / "pyproject.toml").write_text(project)
    (checkout / "uv.lock").write_text("version = 1\n")
    return checkout


@pytest.fixture
def sent() -> list[tuple[str, Any]]:
    return []


@pytest.fixture
def state(checkout: Path, sent: list[tuple[str, Any]]) -> State:
    bus = events.Bus("ns", lambda key, payload: sent.append((key, json.loads(payload))))
    return new_state(checkout, bus)


@pytest.fixture
def launch_targets(mocker: MockerFixture) -> AsyncMock:
    run_child = introspect.run_child

    async def read(dimos_dir: Path, args: list[str], *rest: Any, **kwargs: Any) -> dict[str, Any]:
        if args[0] == "validate_launch":
            return {}
        if args[0] == "targets":
            return {
                "agent": ["api_key"],
                "camera": ["auth.token", "auth.region", "credentials"],
            }
        return await run_child(dimos_dir, args, *rest, **kwargs)

    # The fake checkout has a runnable CLI, but no importable robot blueprint.
    return mocker.patch.object(introspect, "run_child", side_effect=read)


@pytest.fixture
def client(
    state: State, monkeypatch: pytest.MonkeyPatch, launch_targets: AsyncMock
) -> Iterator[TestClient]:
    spawned: list[tuple[int, float | None]] = []
    spawn = launches._spawn

    def remembered(*args: Any) -> int:
        pid = spawn(*args)
        spawned.append((pid, launches.started_time(pid)))
        return pid

    monkeypatch.setattr(launches, "_spawn", remembered)
    with TestClient(create_app(state, background=False)) as test_client:
        yield test_client
    # what a test launched dies with it (the fake dimos sleeps a minute), unless its pid now names another process
    for pid, started in spawned:
        if launches.started_time(pid) == started:
            with suppress(ProcessLookupError, PermissionError):
                os.killpg(pid, signal.SIGKILL)
