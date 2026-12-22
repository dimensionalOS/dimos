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

import asyncio
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from functools import partial
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from typing import Any
from unittest.mock import AsyncMock, Mock

from fastapi.testclient import TestClient
import psutil
import pytest
from pytest_mock import MockerFixture

import dimos
from dimos.core import log_viewer, run_registry
from dimos.core.coordination import process_lifecycle
from dimos.core.run_registry import RunEntry, get_most_recent, stop_entry
from dimos.utils.testing.install import link_dimos
from experimental.gateway import launches, live, logs, shared_config
from experimental.gateway.errors import ApiError
from experimental.gateway.introspect import IntrospectError, run_child
from experimental.gateway.routes import active as active_routes
from experimental.gateway.state import State


def until(check: Callable[[], bool], seconds: float = 10.0) -> None:
    deadline = time.monotonic() + seconds
    while not check():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.05)


def launch_of(client: TestClient) -> dict[str, Any]:
    return client.get("/active").json()["launch"] or {}


def output_has(client: TestClient, text: str) -> Callable[[], bool]:
    return lambda: text in launch_of(client).get("output", "")


def running(client: TestClient) -> Callable[[], bool]:
    return lambda: bool(client.get("/active").json()["running"])


def stopped(client: TestClient) -> Callable[[], bool]:
    return lambda: launch_of(client).get("phase") == "stopped"


def test_launch_runs_dimos_with_exactly_the_config_it_is_sent(client: TestClient) -> None:
    assert client.get("/active").json() == {
        "running": False,
        "runId": None,
        "pid": None,
        "blueprint": None,
        "startedAt": None,
        "logDir": None,
        "launch": None,
    }
    assert client.post("/active/stop").status_code == 409
    config = {"global": {"n_workers": 4, "replay": True}, "modules": {"agent": {"api_key": "k1"}}}
    started = client.post("/active/launch", json={"blueprint": "demo", "config": config})
    assert started.status_code == 200, started.text
    # the fake dimos registers at once, so on a busy machine it can be running before the gateway answers
    assert started.json()["phase"] in ("starting", "running")
    until(output_has(client, "secret k1"))
    # dimos's own defaults: a caller wanting dtop (Desktop does) says so in the config
    until(output_has(client, "dtop None"))
    until(running(client))
    now = client.get("/active").json()
    launch = now["launch"]
    assert now["blueprint"] == "demo" and launch["runId"] == now["runId"]
    assert client.get("/active/id").json() == {"runId": now["runId"]}
    first = launch["output"].splitlines()[0]
    assert "--n-workers=4" in first and "--replay" in first and "run demo" in first
    assert "k1" not in first and "--run-id" not in first
    assert launch["config"] == {
        "global": config["global"],
        "modules": {"agent": {"api_key": launches.HIDDEN}},
    }
    assert client.post("/active/launch", json={"blueprint": "demo"}).status_code == 409
    out = client.post("/active/stop")
    assert out.status_code == 200, out.text
    assert out.json()["output"].startswith(
        f"Stopping {now['runId']} (PID {now['pid']}) with SIGTERM"
    )
    until(stopped(client))
    assert client.get("/active/id").status_code == 409


def test_a_bad_config_or_name_is_refused(client: TestClient) -> None:
    assert client.post("/active/launch", json={}).status_code == 400
    assert (
        client.post("/active/launch", json={"blueprint": "demo", "module": "cam"}).status_code
        == 400
    )
    assert client.post("/active/launch", json={"blueprint": "-x"}).status_code == 400
    assert client.post("/active/launch", json={"blueprint": ""}).status_code == 400
    bad = client.post(
        "/active/launch", json={"blueprint": "demo", "config": {"global": {"robot_iq": 1}}}
    )
    assert bad.status_code == 400 and "robot_iq" in bad.json()["error"]
    assert client.post("/active/exec", json={"args": ["--n-workers=7"]}).status_code == 400
    assert client.post("/active/exec", json={"args": []}).status_code == 400


@pytest.mark.parametrize(
    ("section", "value"), [("global", []), ("modules", False), ("secrets", {}), ("global", None)]
)
def test_wrong_config_sections_are_refused_before_launch_or_relaunch(
    client: TestClient, section: str, value: Any
) -> None:
    bad = {section: value}
    refused = client.post("/active/launch", json={"blueprint": "demo", "config": bad})
    assert refused.status_code == 400 and section in refused.json()["error"]
    assert not launches.launch_file().exists()
    assert not launches.request_file().exists()

    valid = {"global": {}, "modules": {}, "secrets": []}
    started = client.post("/active/launch", json={"blueprint": "demo", "config": valid})
    assert started.status_code == 200
    until(running(client))
    path = launches.request_file()
    saved = json.dumps({**json.loads(path.read_text()), **bad})
    path.write_text(saved)

    refused = client.post("/active/relaunch")
    assert refused.status_code == 400 and section in refused.json()["error"]
    assert client.get("/active").json()["pid"] == started.json()["pid"]
    assert path.read_text() == saved


@pytest.mark.parametrize("scan", ["missing", "stale", "fresh"])
@pytest.mark.parametrize("field", ["blueprint", "module", "args"])
@pytest.mark.parametrize("name", ["", " ", "\t", "demo cam", "-x"])
def test_bad_launch_names_are_refused_before_starting(
    client: TestClient,
    state: State,
    monkeypatch: pytest.MonkeyPatch,
    mocker: MockerFixture,
    scan: str,
    field: str,
    name: str,
) -> None:
    if scan != "missing":
        scanned(state, monkeypatch, stale=scan == "stale")
    start = mocker.spy(launches, "start")
    payload: dict[str, Any] = {field: [name] if field == "args" else name}
    if field != "args":
        payload["module" if field == "blueprint" else "blueprint"] = None
    path = "/active/exec" if field == "args" else "/active/launch"

    response = client.post(path, json=payload)

    assert response.status_code == 400
    assert response.json() == {"error": f"bad name: {name}"}
    start.assert_not_called()
    assert client.get("/active").json()["launch"] is None
    assert not launches.request_file().exists()


@pytest.mark.parametrize(
    ("values", "normalized", "flags"),
    [
        (
            {"replay": "true", "n_workers": 3.0},
            {"replay": True, "n_workers": 3},
            "--n-workers=3 --replay",
        ),
        (
            {"replay": "false", "n_workers": "4"},
            {"replay": False, "n_workers": 4},
            "--n-workers=4 --no-replay",
        ),
    ],
)
def test_launch_and_legacy_relaunch_normalize_saved_globals(
    client: TestClient, values: dict[str, Any], normalized: dict[str, Any], flags: str
) -> None:
    values = {**values, "robot_ip": None}
    normalized = {**normalized, "robot_ip": None}
    started = client.post(
        "/active/launch", json={"blueprint": "demo", "config": {"global": values}}
    )
    assert started.status_code == 200, started.text
    until(output_has(client, f"args {flags} run demo\n"))
    until(running(client))
    assert started.json()["config"] == {"global": normalized, "modules": {}}
    saved = json.loads(launches.request_file().read_text())
    assert saved["global"] == normalized

    # Older gateways persisted the accepted JSON values before Pydantic coercion.
    launches.request_file().write_text(json.dumps({**saved, "global": values}))
    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    assert relaunched.json()["pid"] != started.json()["pid"]
    until(output_has(client, f"args {flags} run demo\n"))
    assert relaunched.json()["config"] == {"global": normalized, "modules": {}}
    assert json.loads(launches.request_file().read_text())["global"] == normalized


@pytest.mark.parametrize("values", [{"replay": "maybe"}, {"n_workers": 2.5}, {"robot_iq": 1}])
def test_invalid_globals_are_rejected_without_spawning(
    client: TestClient, mocker: MockerFixture, values: dict[str, Any]
) -> None:
    spawn = mocker.patch.object(launches, "_spawn")
    response = client.post(
        "/active/launch", json={"blueprint": "demo", "config": {"global": values}}
    )
    assert response.status_code == 400, response.text
    spawn.assert_not_called()
    assert not launches.request_file().exists()


@pytest.mark.parametrize(("blueprint", "phase"), [("demo", "running"), ("slow", "starting")])
def test_invalid_saved_globals_do_not_stop_the_current_launch(
    client: TestClient, mocker: MockerFixture, blueprint: str, phase: str
) -> None:
    started = client.post("/active/launch", json={"blueprint": blueprint})
    assert started.status_code == 200, started.text
    until(output_has(client, "args"))
    until(lambda: launch_of(client).get("phase") == phase)
    saved = json.loads(launches.request_file().read_text())
    invalid = {**saved, "global": {"replay": "maybe"}}
    launches.request_file().write_text(json.dumps(invalid))
    spawn = mocker.patch.object(launches, "_spawn")

    response = client.post("/active/relaunch")

    assert response.status_code == 400, response.text
    spawn.assert_not_called()
    assert launches.alive(started.json()["pid"])
    assert launch_of(client)["phase"] == phase
    assert json.loads(launches.request_file().read_text()) == invalid


def test_direct_start_normalizes_globals(client: TestClient, checkout: Path) -> None:
    started = launches.start(
        checkout, "demo", launches.LaunchConfig(global_={"replay": "false", "n_workers": "3"})
    )
    until(output_has(client, "args --n-workers=3 --no-replay run demo\n"))
    assert started["config"]["global"] == {"replay": False, "n_workers": 3}
    assert json.loads(launches.request_file().read_text())["global"] == {
        "replay": False,
        "n_workers": 3,
    }


def test_nested_launch_and_relaunch_keep_secrets_out_of_args_and_metadata(
    client: TestClient, checkout: Path, launch_targets: AsyncMock
) -> None:
    config = {
        "modules": {
            "camera": {
                "auth": {"token": "nested-token", "region": "west"},
                "credentials": {"Service-A": "private-value", "public.region": "east"},
            }
        },
        "secrets": ["camera.credentials.Service-A"],
    }
    expected_config = {
        "global": {},
        "modules": {
            "camera": {
                "auth": {"token": launches.HIDDEN, "region": "west"},
                "credentials": {"Service-A": launches.HIDDEN, "public.region": "east"},
            }
        },
    }

    def assert_private_launch() -> int:
        until(running(client))
        current = launch_of(client)
        process = psutil.Process(current["pid"])
        env = process.environ()
        assert env["CAMERA__AUTH__TOKEN"] == "nested-token"
        assert json.loads(env["CAMERA__CREDENTIALS"]) == {
            "Service-A": "private-value",
            "public.region": "east",
        }
        assert process.cmdline()[-3:] == ["run", "demo", "--camera.auth.region=west"]
        assert current["config"] == expected_config
        shown = json.dumps(current) + launches.launch_file().read_text()
        assert "nested-token" not in shown
        assert "private-value" not in shown
        assert "--camera.auth.region=west" in current["output"].splitlines()[0]
        return current["pid"]

    started = client.post("/active/launch", json={"blueprint": "demo", "config": config})
    assert started.status_code == 200, started.text
    first_pid = assert_private_launch()
    launch_targets.assert_awaited_once_with(
        checkout, ["targets", "demo"], stdin={"global": {}, "choices": {}}
    )
    launch_targets.reset_mock()

    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    assert assert_private_launch() != first_pid
    launch_targets.assert_any_await(
        checkout, ["targets", "demo"], stdin={"global": {}, "choices": {}}
    )


def test_launch_introspection_receives_global_mode_settings(
    client: TestClient, checkout: Path, launch_targets: AsyncMock
) -> None:
    started = client.post(
        "/active/launch",
        json={
            "blueprint": "demo",
            "config": {
                "global": {"simulation": "mujoco"},
                "modules": {"camera": {"auth.region": "west"}},
            },
        },
    )
    assert started.status_code == 200, started.text
    launch_targets.assert_awaited_once_with(
        checkout, ["targets", "demo"], stdin={"global": {"simulation": "mujoco"}, "choices": {}}
    )


def test_launch_refuses_unreadable_schema_before_spawning_or_saving_config(
    client: TestClient, launch_targets: AsyncMock, mocker: MockerFixture
) -> None:
    launch_targets.side_effect = IntrospectError("blueprint unavailable")
    spawn = mocker.patch.object(launches, "_spawn")
    refused = client.post(
        "/active/launch",
        json={"blueprint": "demo", "config": {"modules": {"camera": {"auth.token": "key"}}}},
    )
    assert refused.status_code == 400
    assert refused.json()["error"] == "could not read launch config fields: blueprint unavailable"
    spawn.assert_not_called()
    assert not launches.launch_file().exists()
    assert not launches.request_file().exists()


def test_a_launch_forgets_what_was_read_of_its_blueprint(client: TestClient, state: State) -> None:
    async def remember(answer: str) -> str:
        return answer

    other = state.introspect_key(["blueprint", "other"])
    for args in (["blueprint", "demo"], ["config", "demo"], ["blueprint", "other"]):
        key = state.introspect_key(args)
        asyncio.run(state.cache.get(key, 600, partial(remember, key)))
    assert client.post("/active/exec", json={"args": ["demo"]}).status_code == 200
    assert set(state.cache.entries) == {other}
    until(running(client))
    key = state.introspect_key(["blueprint", "demo"])
    asyncio.run(state.cache.get(key, 600, partial(remember, "again")))
    assert client.post("/active/relaunch").status_code == 200
    assert set(state.cache.entries) == {other}


def test_a_module_launches_like_a_blueprint_and_exec_relaunches_as_typed(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    started = client.post("/active/launch", json={"module": "cam", "config": {"n_workers": 3}})
    assert started.status_code == 200, started.text
    until(output_has(client, "args"))
    first = launch_of(client)["output"].splitlines()[0]
    assert "run cam" in first and "--n-workers=3" in first
    until(running(client))
    client.post("/active/stop")
    until(stopped(client))
    # Raw commands bypass structured validation, including validation of inherited env values.
    monkeypatch.setenv("N_WORKERS", "invalid")
    typed = client.post("/active/exec", json={"args": ["demo", "--n-workers=7"]})
    assert typed.status_code == 200, typed.text
    until(running(client))
    assert launch_of(client)["output"].splitlines()[0].endswith("run demo --n-workers=7")
    old = client.get("/active").json()["runId"]
    again = client.post("/active/relaunch")
    assert again.status_code == 200, again.text
    until(running(client))
    assert client.get("/active").json()["runId"] != old
    assert launch_of(client)["output"].splitlines()[0].endswith("run demo --n-workers=7")


def test_a_launch_that_registers_before_the_answer_answers_running(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    remember = launches._remember

    def remember_late(blueprint: str, pid: int, *rest: Any) -> None:
        until(lambda: any(int(run["pid"]) == pid for run in launches.registry_runs()))
        remember(blueprint, pid, *rest)

    monkeypatch.setattr(launches, "_remember", remember_late)
    started = client.post("/active/launch", json={"blueprint": "demo"})
    assert started.status_code == 200, started.text
    assert started.json()["phase"] == "running"


def test_relaunch_waits_for_the_stopped_run_to_be_reaped(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    reap = launches._wait_then_tell

    def slow_reap(child: subprocess.Popen[bytes]) -> None:
        until(lambda: psutil.Process(child.pid).status() == psutil.STATUS_ZOMBIE, 60)
        time.sleep(0.5)
        reap(child)

    monkeypatch.setattr(launches, "_wait_then_tell", slow_reap)
    client.post("/active/launch", json={"blueprint": "demo"})
    until(running(client))
    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    until(running(client))
    client.post("/active/stop")
    until(stopped(client))


def test_a_launch_right_after_a_stop_starts(
    client: TestClient, monkeypatch: pytest.MonkeyPatch
) -> None:
    reap = launches._wait_then_tell

    def slow_reap(child: subprocess.Popen[bytes]) -> None:
        until(lambda: psutil.Process(child.pid).status() == psutil.STATUS_ZOMBIE, 60)
        time.sleep(0.5)
        reap(child)

    monkeypatch.setattr(launches, "_wait_then_tell", slow_reap)
    client.post("/active/launch", json={"blueprint": "demo"})
    until(running(client))
    assert client.post("/active/stop").status_code == 200
    launched = client.post("/active/launch", json={"blueprint": "demo"})
    assert launched.status_code == 200, launched.text
    until(running(client))
    client.post("/active/stop")
    until(stopped(client))


def test_relaunch_starts_the_last_launch_with_its_secrets(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned(state, monkeypatch)
    assert client.post("/active/relaunch").status_code == 409
    config = {"global": {"n_workers": 2}, "modules": {"agent": {"api_key": "k2"}}}
    client.post("/active/launch", json={"blueprint": "demo", "config": config})
    until(running(client))
    first = client.get("/active").json()["runId"]
    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    until(output_has(client, "secret k2"))
    until(running(client))
    second = client.get("/active").json()["runId"]
    assert second != first and launch_of(client)["config"]["global"] == {"n_workers": 2}
    client.post("/active/stop")
    until(stopped(client))
    # a stopped launch relaunches too
    assert client.post("/active/relaunch").status_code == 200
    until(running(client))
    assert client.get("/active").json()["runId"] not in (first, second)


def test_a_launch_stopped_while_starting_is_stopped_not_failed(client: TestClient) -> None:
    client.post("/active/launch", json={"blueprint": "slow"})
    until(output_has(client, "args"))
    assert client.post("/active/stop").status_code == 200
    launch = launch_of(client)
    assert launch["phase"] == "stopped" and launch["error"] is None


def test_relaunch_restarts_a_launch_stuck_starting(client: TestClient) -> None:
    started = client.post("/active/launch", json={"blueprint": "slow"})
    assert started.status_code == 200, started.text
    stuck_pid = started.json()["pid"]
    until(output_has(client, "args"))
    assert launch_of(client)["phase"] == "starting"
    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    assert relaunched.json()["phase"] == "starting" and relaunched.json()["pid"] != stuck_pid
    assert not launches.alive(stuck_pid)


@pytest.mark.parametrize("blueprint", ["demo", "slow"])
@pytest.mark.parametrize(
    ("name", "status"),
    [
        ("", 400),
        (" ", 400),
        ("demo cam", 400),
        ("-x", 400),
        (None, 400),
        (7, 400),
        ("None", 404),
        ("removed-blueprint", 404),
    ],
)
def test_relaunch_refuses_bad_saved_names_before_stopping(
    client: TestClient,
    state: State,
    monkeypatch: pytest.MonkeyPatch,
    mocker: MockerFixture,
    blueprint: str,
    name: Any,
    status: int,
) -> None:
    first = client.post("/active/launch", json={"blueprint": blueprint})
    assert first.status_code == 200
    until(output_has(client, "args"))
    if blueprint == "demo":
        until(running(client))
    request = json.loads(launches.request_file().read_text())
    request["blueprint"] = name
    launches.request_file().write_text(json.dumps(request))
    scanned(state, monkeypatch)
    stop = mocker.spy(launches, "stop")
    start = mocker.spy(launches, "start")

    response = client.post("/active/relaunch")

    assert response.status_code == status
    stop.assert_not_called()
    start.assert_not_called()
    assert launch_of(client)["pid"] == first.json()["pid"]
    assert launches.alive(first.json()["pid"])


@pytest.mark.parametrize(
    ("values", "error"),
    [
        ([], "global"),
        ({"n_workers": "invalid"}, "n_workers"),
        ({"record": "sqlite"}, "record-topics"),
    ],
)
def test_replace_checks_the_new_settings_before_stopping_the_current_run(
    client: TestClient, launch_targets: AsyncMock, values: Any, error: str
) -> None:
    launch_targets.side_effect = run_child
    module = {"module": "demo-calculator-skill"}
    first = client.post("/active/launch", json=module).json()
    until(running(client))
    saved = launches.request_file().read_bytes()

    refused = client.post("/active/relaunch", json={**module, "config": {"global": values}})

    assert refused.status_code == 400 and error in refused.json()["error"]
    assert client.get("/active").json()["pid"] == first["pid"]
    assert launches.request_file().read_bytes() == saved

    replaced = client.post(
        "/active/relaunch", json={**module, "config": {"global": {"n_workers": 2}}}
    )
    assert replaced.status_code == 200 and replaced.json()["pid"] != first["pid"]
    until(running(client))
    repeated = client.post("/active/relaunch")
    assert repeated.status_code == 200 and repeated.json()["config"]["global"] == {"n_workers": 2}


def test_relaunch_accepts_a_saved_null_global_option(
    client: TestClient, launch_targets: AsyncMock
) -> None:
    launch_targets.side_effect = run_child
    request = {"module": "demo-calculator-skill", "config": {"global": {"n_workers": None}}}
    started = client.post("/active/launch", json=request)
    assert started.status_code == 200
    until(running(client))

    repeated = client.post("/active/relaunch")

    assert repeated.status_code == 200, repeated.text
    assert repeated.json()["pid"] != started.json()["pid"]
    until(running(client))


def test_replace_validates_checkout_dotenv_and_honors_launch_environment(
    client: TestClient, checkout: Path, launch_targets: AsyncMock, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("PYTHONPATH", link_dimos(checkout))
    monkeypatch.delenv("PYTEST_VERSION", raising=False)
    monkeypatch.delenv("DEMOCALCULATORSKILL__DEFAULT_RPC_TIMEOUT", raising=False)
    launch_targets.side_effect = run_child
    module = {"module": "demo-calculator-skill"}
    started = client.post("/active/launch", json=module)
    assert started.status_code == 200
    until(running(client))
    saved = launches.request_file().read_bytes()
    (checkout / ".env").write_text("DEMOCALCULATORSKILL__DEFAULT_RPC_TIMEOUT=invalid\n")

    refused = client.post("/active/relaunch", json=module)

    assert refused.status_code == 400 and "default_rpc_timeout" in refused.json()["error"]
    active = client.get("/active").json()
    assert active["running"] and active["pid"] == started.json()["pid"]
    assert launches.request_file().read_bytes() == saved
    config = {
        "modules": {"democalculatorskill": {"default_rpc_timeout": 2}},
        "secrets": ["democalculatorskill.default_rpc_timeout"],
    }
    accepted = client.post("/active/relaunch", json={**module, "config": config})
    assert accepted.status_code == 200, accepted.text
    assert accepted.json()["pid"] != started.json()["pid"]
    until(running(client))


def hold_validation(launch_targets: AsyncMock) -> tuple[threading.Semaphore, threading.Event]:
    """Validation children that wait: `entered` counts them, `release` lets them answer."""
    entered, release = threading.Semaphore(0), threading.Event()

    async def validate(dimos_dir: Path, args: list[str], **kwargs: Any) -> dict[str, Any]:
        if args[0] == "validate_launch":
            entered.release()
            assert release.wait(60)
        return {}

    launch_targets.side_effect = validate
    return entered, release


def stop_here(client: TestClient) -> None:
    assert client.post("/active/stop").status_code == 200


def stop_in_a_terminal(client: TestClient) -> None:
    """`dimos stop`: the gateway only finds the run gone from the registry."""
    entry = get_most_recent()
    assert entry is not None
    message, stopped = stop_entry(entry)
    assert stopped, message


def test_relaunch_refuses_a_legacy_run_before_preparation(
    client: TestClient, mocker: MockerFixture
) -> None:
    legacy = RunEntry("legacy", os.getpid(), "demo", "T0", "/tmp")
    mocker.patch.object(launches, "_stop_target", return_value=legacy)
    prepare = mocker.patch.object(launches, "_prepare")
    stop = mocker.patch.object(launches, "stop")

    response = client.post("/active/relaunch", json={"blueprint": "demo"})

    assert response.status_code == 409
    assert "original launch environment" in response.json()["error"]
    prepare.assert_not_called()
    stop.assert_not_called()


def test_relaunch_does_not_retarget_after_reading_the_request(
    home: Path, mocker: MockerFixture
) -> None:
    original = RunEntry("original", os.getpid(), "demo", "T0", str(home))
    original.save()
    launches._save(
        dict(
            pid=original.pid,
            process_start_id=original.process_start_id,
            run_id=original.run_id,
            blueprint="demo",
            started_at="T0",
        )
    )
    launches.request_file().write_text('{"blueprint":"demo"}')

    def change_registration(name: str) -> None:
        original.remove()
        RunEntry("replacement", original.pid, name, "T1", str(home)).save()

    stop = mocker.patch.object(launches, "stop_entry")
    prepare = mocker.patch.object(launches, "_prepare")
    with pytest.raises(ApiError, match="not started"):
        launches.relaunch(home, change_registration)
    stop.assert_not_called()
    prepare.return_value.assert_not_called()


def test_idle_relaunch_does_not_stop_a_run_that_appears_during_preparation(
    home: Path, mocker: MockerFixture
) -> None:
    spawn = Mock()

    def prepare(*args: Any, **kwargs: Any) -> Mock:
        RunEntry("terminal", os.getpid(), "demo", "T1", str(home)).save()
        return spawn

    mocker.patch.object(launches, "_prepare", side_effect=prepare)
    stop = mocker.patch.object(launches, "stop_entry")
    with pytest.raises(launches.StillRunningError, match="terminal"):
        launches.relaunch(home, lambda name: None, ("demo", launches.LaunchConfig()))
    stop.assert_not_called()
    spawn.assert_not_called()


@pytest.mark.parametrize(
    ("body", "change"),
    [
        (None, stop_here),
        ({"blueprint": "demo"}, stop_here),
        ({"blueprint": "demo"}, stop_in_a_terminal),
    ],
)
def test_a_relaunch_does_not_start_after_a_stop_during_its_check(
    client: TestClient,
    launch_targets: AsyncMock,
    mocker: MockerFixture,
    body: dict[str, Any] | None,
    change: Callable[[TestClient], None],
) -> None:
    pid = client.post("/active/launch", json={"blueprint": "demo"}).json()["pid"]
    until(running(client))
    entered, release = hold_validation(launch_targets)
    with ThreadPoolExecutor() as pool:
        try:
            replacing = pool.submit(client.post, "/active/relaunch", json=body)
            assert entered.acquire(timeout=10)
            # answered while the relaunch is still being checked
            pool.submit(change, client).result(timeout=20)
            until(lambda: not launches.alive(pid))
            spawn = mocker.spy(launches, "_spawn")
        finally:
            release.set()
        refused = replacing.result(timeout=10)
    assert refused.status_code == 409 and refused.json()["error"].startswith("not started")
    spawn.assert_not_called()
    assert not client.get("/active").json()["running"]
    # and nothing is left held: with nothing running, the next one is an ordinary start
    assert client.post("/active/relaunch", json={"blueprint": "demo"}).status_code == 200


def test_one_of_two_replacements_validated_against_the_same_run_starts(
    client: TestClient, launch_targets: AsyncMock, mocker: MockerFixture
) -> None:
    first = client.post("/active/launch", json={"blueprint": "demo"}).json()
    until(running(client))
    entered, release = hold_validation(launch_targets)
    spawn = mocker.spy(launches, "_spawn")
    with ThreadPoolExecutor() as pool:
        try:
            replacing = [
                pool.submit(
                    client.post,
                    "/active/relaunch",
                    json={"blueprint": "demo", "config": {"global": {"n_workers": workers}}},
                )
                for workers in (2, 3)
            ]
            assert entered.acquire(timeout=10) and entered.acquire(timeout=10)
        finally:
            release.set()
        answers = [future.result(timeout=10) for future in replacing]
    assert sorted(answer.status_code for answer in answers) == [200, 409]
    assert spawn.call_count == 1
    won = next(answer.json() for answer in answers if answer.status_code == 200)
    until(running(client))
    assert client.get("/active").json()["pid"] == won["pid"] != first["pid"]
    assert json.loads(launches.request_file().read_text())["global"] == won["config"]["global"]


@pytest.mark.parametrize(
    ("schema", "error"),
    [(IntrospectError("schema unavailable"), "schema unavailable"), ({"camera": ["rate"]}, "auth")],
)
def test_relaunch_keeps_the_running_blueprint_when_module_config_no_longer_loads(
    client: TestClient, launch_targets: AsyncMock, schema: Any, error: str
) -> None:
    config = {"modules": {"camera": {"auth": {"region": "west"}}}}
    started = client.post("/active/launch", json={"blueprint": "demo", "config": config})
    assert started.status_code == 200
    until(running(client))
    saved = launches.request_file().read_bytes()
    launch_targets.side_effect = [schema]

    refused = client.post("/active/relaunch")

    assert refused.status_code == 400
    assert error in refused.json()["error"]
    assert client.get("/active").json()["pid"] == started.json()["pid"]
    assert launches.request_file().read_bytes() == saved


def camera_module(checkout: Path) -> Path:
    """The file of a module the served checkout runs as `demo`, with one setting."""
    robot = checkout / "dimos" / "robot"
    robot.mkdir(parents=True)
    extend = "from pkgutil import extend_path\n__path__ = extend_path(__path__, __name__)\n"
    (robot / "__init__.py").write_text(extend)
    # dimos.constants imports names from dimos/__init__.py, so the stand-in keeps the real one.
    real = (Path(dimos.__path__[0]) / "__init__.py").read_text()
    (robot.parent / "__init__.py").write_text(real + extend)
    (robot / "all_blueprints.py").write_text(
        'all_blueprints = {}\nall_modules = {"demo": "dimos.robot.camera.Camera"}\n'
        "all_commands = {}\noptional_imports = {}\n"
    )
    source = robot / "camera.py"
    source.write_text(
        "from typing import Literal\n"
        "from dimos.core.module import Module, ModuleConfig\n"
        "class CameraConfig(ModuleConfig):\n    mode: str = 'photo'\n"
        "class Camera(Module):\n    config: CameraConfig\n"
    )
    return source


def test_a_launch_the_checkout_could_not_validate_is_not_reported_as_a_bad_config(
    client: TestClient, checkout: Path, launch_targets: AsyncMock
) -> None:
    source = camera_module(checkout)
    launch_targets.side_effect = run_child
    started = client.post("/active/launch", json={"blueprint": "demo"}).json()
    until(running(client))
    source.write_text("import a_package_this_checkout_lacks\n")

    refused = client.post("/active/relaunch")

    assert refused.status_code == 500, refused.text
    assert refused.json()["error"].startswith("could not validate the launch")
    assert "a_package_this_checkout_lacks" in refused.json()["error"]
    assert client.get("/active").json()["pid"] == started["pid"]


@pytest.mark.parametrize("secrets", [[], ["camera.mode"]], ids=["flag", "environment"])
def test_relaunch_keeps_the_run_when_a_module_field_rejects_its_old_value(
    client: TestClient, checkout: Path, launch_targets: AsyncMock, secrets: list[str]
) -> None:
    source = camera_module(checkout)
    module = source.read_text()
    launch_targets.side_effect = run_child
    start = client.post(
        "/active/launch",
        json={
            "blueprint": "demo",
            "config": {"modules": {"camera": {"mode": "video"}}, "secrets": secrets},
        },
    )
    assert start.status_code == 200, start.text
    until(running(client))
    pid = start.json()["pid"]
    saved = launches.request_file().read_bytes()

    source.write_text(module.replace("mode: str", "mode: Literal['photo']"))
    refused = client.post("/active/relaunch")
    assert refused.status_code == 400, refused.text
    assert "camera.mode" in refused.json()["error"]
    assert "video" not in refused.json()["error"]
    assert client.get("/active").json()["pid"] == pid and launches.alive(pid)
    assert launches.request_file().read_bytes() == saved

    source.write_text(module)
    retried = client.post("/active/relaunch")
    assert retried.status_code == 200, retried.text
    until(running(client))
    assert retried.json()["pid"] != pid


def test_relaunch_copies_a_run_the_gateway_did_not_launch(
    client: TestClient, tmp_path: Path, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned(state, monkeypatch)
    command = [sys.executable, "-c", "import time; time.sleep(60)", "run", "outside"]
    env = {**os.environ, "OUTSIDE_RUN": "yes"}
    outside = subprocess.Popen(command, cwd=tmp_path, env=env, start_new_session=True)
    threading.Thread(target=outside.wait, daemon=True).start()
    RunEntry(
        run_id="20260101-120000-outside",
        pid=outside.pid,
        process_start_id=process_lifecycle.process_start_id(outside.pid),
        blueprint="outside",
        started_at="2026-01-01T12:00:00+00:00",
        log_dir=str(tmp_path),
    ).save()
    assert client.get("/active").json()["blueprint"] == "outside"
    relaunched = client.post("/active/relaunch")
    assert relaunched.status_code == 200, relaunched.text
    # the stop reaped it; poll() could miss a reap the waiting thread has not finished recording
    assert outside.wait() is not None
    again = psutil.Process(relaunched.json()["pid"])
    assert again.cmdline()[-2:] == ["run", "outside"]
    assert again.cwd() == str(tmp_path.resolve())
    assert again.environ()["OUTSIDE_RUN"] == "yes"
    assert relaunched.json()["blueprint"] == "outside"


def test_a_run_started_elsewhere_is_the_active_one(client: TestClient) -> None:
    RunEntry(
        run_id="20260101-120000-demo",
        pid=os.getpid(),
        blueprint="demo",
        started_at="2026-01-01T12:00:00+00:00",
        log_dir="/tmp/x",
    ).save()
    now = client.get("/active").json()
    assert (now["running"], now["runId"], now["pid"], now["launch"]) == (
        True,
        "20260101-120000-demo",
        os.getpid(),
        None,
    )
    refused = client.post("/active/launch", json={"blueprint": "demo"})
    assert refused.status_code == 409 and "stop it first" in refused.json()["error"]


def test_a_failed_launch_reports_its_last_output_line(client: TestClient) -> None:
    client.post("/active/launch", json={"blueprint": "fail"})
    until(lambda: launch_of(client).get("phase") == "failed")
    assert launch_of(client)["error"] == "ValueError: no robot answered"


def test_logs_of_the_active_run_and_past_ones(client: TestClient, home: Path) -> None:
    assert client.get("/active/log").status_code == 409
    assert client.get("/history").json() == {"runs": []}
    assert client.get("/history/latest/logs").status_code == 404
    for run_id in ("20260101-110000-old", "20260101-120000-demo"):
        (home / "logs" / run_id).mkdir(parents=True)
    run = home / "logs" / "20260101-120000-demo"
    lines = [
        {"timestamp": "2026-01-01T12:00:01", "level": "info", "event": "hello", "logger": "a"},
        {"timestamp": "2026-01-01T12:00:02", "level": "error", "event": "boom", "logger": "b"},
    ]
    (run / "main.jsonl").write_text("".join(json.dumps(line) + "\n" for line in lines))
    (home / "logs" / "20260101-110000-old" / "main.jsonl").write_text("")
    page = client.get("/history/latest/logs").json()
    assert page["runId"] == "20260101-120000-demo"
    assert [record["event"] for record in page["records"]] == ["hello", "boom"]
    assert page["loggers"] == ["a", "b"]
    past = client.get("/history").json()["runs"]
    assert [past_run["runId"] for past_run in past] == [
        "20260101-120000-demo",
        "20260101-110000-old",
    ]
    assert past[0]["endedAt"] == "2026-01-01T12:00:02" and not past[0]["running"]
    # neither is in the registry: the blueprint comes from the id, the start from the log
    assert (past[0]["blueprint"], past[0]["startedAt"]) == ("demo", "2026-01-01T12:00:01")
    assert (past[1]["blueprint"], past[1]["startedAt"]) == ("old", None)
    assert client.get("/history/latest").json()["logDir"] == str(run)
    assert client.get("/history/20990101-000000-nope").status_code == 404
    errors = client.get("/history/20260101-120000-demo/logs?level=error").json()
    assert [record["event"] for record in errors["records"]] == ["boom"]
    assert client.get("/history/20990101-000000-nope/logs").status_code == 404
    RunEntry(
        run_id="20260101-120000-demo",
        pid=os.getpid(),
        blueprint="demo",
        started_at="2026-01-01T12:00:00+00:00",
        log_dir=str(run),
    ).save()
    with (run / "main.jsonl").open("a") as handle:
        handle.write(json.dumps({"level": "info", "event": "later"}) + "\n")
    tail = client.get(f"/active/log?after={page['offset']}").json()
    assert [record["event"] for record in tail["records"]] == ["later"]
    assert client.get("/history").json()["runs"][0]["running"]


def test_latest_log_uses_the_same_run_as_history(client: TestClient, home: Path) -> None:
    terminal_id = "20260101-100000-terminal"
    terminal = home / "other-checkout" / "custom-log-directory"
    terminal.mkdir(parents=True)
    (terminal / "main.jsonl").write_text(json.dumps({"event": terminal_id}) + "\n")
    RunEntry(terminal_id, os.getpid(), "terminal", "2026-01-01T10:00:00Z", str(terminal)).save()

    for hour in ("09", "11"):
        local_id = f"20260101-{hour}0000-local"
        local = home / "logs" / local_id
        local.mkdir(parents=True)
        (local / "main.jsonl").write_text(json.dumps({"event": local_id}) + "\n")
        newest = max(local_id, terminal_id)
        assert client.get("/history/latest").json()["runId"] == newest
        page = client.get("/history/latest/logs").json()
        assert page == client.get(f"/history/{newest}/logs").json()
        assert page["runId"] == newest
        assert [record["event"] for record in page["records"]] == [newest]


def test_history_rejects_symlinks_and_filters_levels_case_insensitively(
    client: TestClient, home: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    def write_log(directory: Path, *records: dict[str, str]) -> None:
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "main.jsonl").write_text(
            "".join(json.dumps(record) + "\n" for record in records)
        )

    def events(url: str) -> list[str]:
        return [record["event"] for record in client.get(url).json()["records"]]

    logs_dir, run_a, custom_id = home / "logs", "20260101-120000-demo", "20260101-100000-custom"
    write_log(
        logs_dir / run_a,
        {"level": "warning", "event": "warn_a"},
        {"level": "error", "event": "fault_a"},
    )
    custom_dir = home / "custom-logs"
    write_log(custom_dir, {"event": "custom_ok"})
    write_log(logs_dir / custom_id, {"event": "shadowed"})
    RunEntry(custom_id, os.getpid(), "custom", "2026-01-01T10:00:00Z", str(custom_dir)).save()

    outside = home / "outside"
    write_log(outside, {"level": "error", "event": "leaked"})
    sym_dir, sym_file, reg_sym = (
        "20260101-130000-symd",
        "20260101-140000-symf",
        "20260101-150000-regsym",
    )
    (logs_dir / sym_dir).symlink_to(outside)
    (logs_dir / sym_file).mkdir()
    (logs_dir / sym_file / "main.jsonl").symlink_to(outside / "main.jsonl")
    write_log(logs_dir / reg_sym, {"event": "wrong_fallback"})
    RunEntry(reg_sym, os.getpid(), "sym", "2026-01-01T15:00:00Z", str(logs_dir / sym_dir)).save()

    assert [run["runId"] for run in client.get("/history").json()["runs"]] == [run_a, custom_id]
    assert client.get("/history/latest").json()["runId"] == run_a
    assert events(f"/history/{custom_id}/logs") == ["custom_ok"]
    assert events(f"/history/{run_a}/logs?level=ERROR") == ["fault_a"]
    assert events(f"/history/{run_a}/logs?level=WARNING") == ["warn_a", "fault_a"]
    assert client.get("/active/log").status_code == 404
    for bad in (sym_dir, sym_file, reg_sym, f"{run_a}%2F..%2F{custom_id}"):
        assert client.get(f"/history/{bad}/logs").status_code == 404, bad

    logs_link = home / "logs-link"
    logs_link.symlink_to(logs_dir)
    monkeypatch.setattr(logs, "LOG_DIR", logs_link)
    assert client.get(f"/history/{run_a}/logs").status_code == 200
    assert client.get(f"/history/{sym_dir}/logs").status_code == 404
    assert client.get(f"/history/{sym_file}/logs").status_code == 404
    logs_link.unlink()
    logs_link.symlink_to(logs_link)
    assert events(f"/history/{custom_id}/logs") == ["custom_ok"]


def test_history_lists_run_with_missing_registered_folder(client: TestClient, home: Path) -> None:
    run_id = "20260101-123000-moved"
    run_dir = home / "logs" / run_id
    run_dir.mkdir(parents=True)
    (run_dir / "main.jsonl").write_text('{"event": "moved_ok"}\n')
    RunEntry(run_id, 2_000_000_000, "moved", "2026-01-01T12:30:00Z", str(home / "gone")).save()
    log_response = client.get(f"/history/{run_id}/logs")
    assert [run["runId"] for run in client.get("/history").json()["runs"]] == [run_id]
    assert log_response.status_code == 200
    assert [record["event"] for record in log_response.json()["records"]] == ["moved_ok"]


def test_live_run_without_log_does_not_fall_back_to_saved_copy(
    client: TestClient, home: Path
) -> None:
    run_id = "20260101-124000-live"
    shadow_dir = home / "logs" / run_id
    shadow_dir.mkdir(parents=True)
    (shadow_dir / "main.jsonl").write_text('{"event": "shadow"}\n')
    custom_dir = home / "custom-live"
    custom_dir.mkdir()
    RunEntry(run_id, os.getpid(), "live", "2026-01-01T12:40:00Z", str(custom_dir)).save()

    assert client.get("/history").json()["runs"] == []
    assert client.get("/active/log").status_code == 404
    assert client.get(f"/history/{run_id}/logs").status_code == 404

    (custom_dir / "main.jsonl").write_text('{"event": "live_ok"}\n')
    active_response = client.get("/active/log")
    history_log_response = client.get(f"/history/{run_id}/logs")
    assert [run["runId"] for run in client.get("/history").json()["runs"]] == [run_id]
    assert active_response.status_code == 200
    assert [record["event"] for record in active_response.json()["records"]] == ["live_ok"]
    assert history_log_response.status_code == 200
    assert [record["event"] for record in history_log_response.json()["records"]] == ["live_ok"]


def test_history_recovers_moved_log_after_pid_reuse(
    client: TestClient, home: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(process_lifecycle, "_PROC_ROOT", None)
    process_start_times = {11: 990.0, 22: 1002.0}
    monkeypatch.setattr(run_registry, "is_pid_alive", process_start_times.__contains__)
    monkeypatch.setattr(process_lifecycle, "started_time", process_start_times.__getitem__)
    monkeypatch.setattr(launches, "started_time", process_start_times.__getitem__)
    run_id = "20260101-125000-reused"
    saved_dir = home / "logs" / run_id
    saved_dir.mkdir(parents=True)
    (saved_dir / "main.jsonl").write_text(
        '{"timestamp": "2026-01-01T12:50:05Z", "event": "recovered"}\n'
    )
    registered = home / "custom"
    entry = RunEntry(run_id, 22, "reused", "2026-01-01T12:50:00Z", str(registered))
    entry.save()
    os.utime(entry.registry_path, (1000, 1000))

    runs = client.get("/history").json()["runs"]
    assert [(run["runId"], run["running"], run["endedAt"]) for run in runs] == [
        (run_id, False, "2026-01-01T12:50:05Z")
    ]
    assert client.get("/history/latest").json()["logDir"] == str(saved_dir)
    for url in (f"/history/{run_id}/logs", "/history/latest/logs"):
        response = client.get(url)
        assert response.status_code == 200
        assert [record["event"] for record in response.json()["records"]] == ["recovered"]
    assert client.get("/active/log").status_code == 409
    assert live.live_run_id() is None
    assert launches._running() is None

    # A readable log for the newer, stopped run must not hide the older live run.
    registered.mkdir()
    (registered / "main.jsonl").write_text('{"event":"stopped"}\n')
    assert logs.find(home, run_id, registered_only=True) is None
    live_id = "20260101-120000-live"
    live_dir = home / "live"
    live_dir.mkdir()
    (live_dir / "main.jsonl").write_text('{"event":"live"}\n')
    RunEntry(live_id, 11, "live", "2026-01-01T12:00:00Z", str(live_dir)).save()
    page = client.get("/active/log").json()
    assert page["runId"] == live.live_run_id() == live_id
    target = launches._running()
    assert target is not None and target.entry is not None
    assert (target.entry.run_id, target.pid, target.start_id) == (live_id, 11, 990.0)
    assert [record["event"] for record in page["records"]] == ["live"]


@pytest.mark.parametrize("swap", ["folder", "file"])
def test_logs_reject_swapped_symlink(home: Path, swap: str) -> None:
    run_id = "20260101-180000-swap"
    run_dir, other_dir = home / "logs" / run_id, home / "logs" / "20260101-170000-other"
    for directory, line in (
        (run_dir, '{"timestamp": "2026-01-01T18:00:01Z", "event": "ok"}\n'),
        (other_dir, '{"timestamp": "2099-01-01T00:00:00Z", "event": "leaked"}\n'),
    ):
        directory.mkdir(parents=True)
        (directory / "main.jsonl").write_text(line)
    found = logs.find(home, run_id)
    assert found == (run_id, run_dir / "main.jsonl")
    log_file = found[1]
    if swap == "folder":
        run_dir.rename(home / "moved-swap")
        run_dir.symlink_to(other_dir)
    else:
        log_file.unlink()
        log_file.symlink_to(other_dir / "main.jsonl")
    assert logs.read(log_file, run_id, after=None, limit=50)["records"] == []
    assert logs.first_time(log_file) is None and logs.last_time(log_file) is None


def test_registered_log_cannot_switch_checkouts_between_lookup_and_read(home: Path) -> None:
    current = home / "current"
    for checkout in ("first", "second"):
        directory = home / checkout / "custom"
        directory.mkdir(parents=True)
        (directory / "main.jsonl").write_text(json.dumps({"event": checkout}) + "\n")
    current.symlink_to(home / "first")
    RunEntry("demo", os.getpid(), "demo", "T0", str(current / "custom")).save()
    found = logs.find(home, "demo", registered_only=True)
    assert found is not None
    run_id, file = found
    assert logs.read(file, run_id, None, 1)["records"][0]["event"] == "first"
    current.unlink()
    current.symlink_to(home / "second")
    assert logs.read(file, run_id, None, 1)["records"] == []


def test_recordings_is_the_standard_directory(
    client: TestClient, tmp_path: Path, checkout: Path
) -> None:
    # the served checkout isn't the gateway's own (Desktop's pinned copy serves the user's): its default, as its own
    # dimos would pick it, never the copy's recordings/ (replaced on the next move)
    assert client.get("/history/recordings").json() == {
        "path": str(tmp_path / "state" / "recordings")
    }
    (checkout / ".git").mkdir()
    assert client.get("/history/recordings").json() == {"path": str(checkout / "recordings")}
    (tmp_path / "dimos_home").mkdir(exist_ok=True)
    (tmp_path / "dimos_home" / "config.yaml").write_text(
        f"recordings:\n  dir: {tmp_path / 'recs'}\n"
    )
    shared_config.shared_config.cache_clear()
    assert client.get("/history/recordings").json() == {"path": str(tmp_path / "recs")}


def recording_dir_of_a_launch(client: TestClient, spawn: Any, checkout: Path) -> Path:
    """Where a run the gateway launches records: the served checkout's dimos, in the run's own environment."""
    assert (
        client.post(
            "/active/launch", json={"blueprint": "demo", "config": {"record": "sqlite"}}
        ).status_code
        == 200
    )
    run_env = spawn.call_args.args[3]
    # the run's python finds the checkout's dimos (its cwd), as the checkout's venv would
    writer = subprocess.check_output(
        [
            sys.executable,
            "-c",
            "from dimos.memory.tap import recording_dir; print(recording_dir())",
        ],
        cwd=checkout,
        env={**run_env, "DIMOS_RUN_ID": "one-run"},
        text=True,
    )
    return Path(writer.strip()).parent


def test_a_launch_records_where_history_recordings_says(
    client: TestClient,
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    checkout: Path,
    mocker: MockerFixture,
) -> None:
    # a git checkout whose dimos is this one, so a run's own default is computed from the served checkout
    (checkout / ".git").mkdir()
    monkeypatch.setenv("PYTHONPATH", link_dimos(checkout))
    spawn = mocker.spy(launches, "_spawn")
    # nothing names a folder: no variable, no recordingsDir, no config.yaml (the fixture's DIMOS_APP has only a home)
    monkeypatch.delenv("DIMOS_RECORDINGS_DIR", raising=False)
    assert not (tmp_path / "dimos_home" / "config.yaml").exists()
    folder = client.get("/history/recordings").json()["path"]
    assert folder == str(checkout / "recordings")
    assert recording_dir_of_a_launch(client, spawn, checkout) == Path(folder)
    assert "DIMOS_RECORDINGS_DIR" not in spawn.call_args.args[3]
    assert client.post("/active/stop").status_code == 200
    # only the variable names a folder: the gateway answers it, and a run records there
    by_variable = tmp_path / "by_variable"
    monkeypatch.setenv("DIMOS_RECORDINGS_DIR", str(by_variable))
    assert client.get("/history/recordings").json() == {"path": str(by_variable)}
    assert recording_dir_of_a_launch(client, spawn, checkout) == by_variable
    assert client.post("/active/stop").status_code == 200
    # Desktop 0.2.289 and older: config.yaml and the gateway's DIMOS_RECORDINGS_DIR both hold its written default
    old_default = tmp_path / "dimos_home" / "recordings"
    (tmp_path / "dimos_home").mkdir(exist_ok=True)
    (tmp_path / "dimos_home" / "config.yaml").write_text(f"recordings:\n  dir: {old_default}\n")
    monkeypatch.setenv("DIMOS_RECORDINGS_DIR", str(old_default))
    shared_config.shared_config.cache_clear()
    assert client.get("/history/recordings").json() == {"path": str(old_default)}
    assert recording_dir_of_a_launch(client, spawn, checkout) == old_default


@pytest.mark.parametrize("reading", [None, ":11:9000"])
def test_missing_identity_blocks_stop_and_saved_copy(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, reading: str | None
) -> None:
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(log_viewer, "LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr(logs, "LOG_DIR", tmp_path / "logs")
    signals = Mock(spec=["getpid", "kill"], getpid=lambda: 77)
    monkeypatch.setattr(run_registry, "os", signals)
    monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: not signals.kill.called)
    monkeypatch.setattr(launches, "_reaped", {})
    identities = {11: reading, 22: "boot:22:8000"}
    monkeypatch.setattr(process_lifecycle, "process_start_id", identities.get)
    monkeypatch.setattr(launches, "_record", lambda: None)
    for name, pid, identity in (("older", 22, "boot:22:8000"), ("recent", 11, "boot:11:9000")):
        RunEntry(name, pid, "demo", "T0", str(tmp_path / name), process_start_id=identity).save()
    saved = tmp_path / "logs" / "recent" / "main.jsonl"
    saved.parent.mkdir(parents=True)
    saved.write_text("shadow")

    with pytest.raises(ApiError, match="recent"):
        launches.stop()
    signals.kill.assert_not_called()
    assert get_most_recent() is None
    assert log_viewer.resolve_log_path("recent") is None
    assert logs.find(tmp_path, "recent") is None
    assert not logs.history(tmp_path)

    registered = tmp_path / "recent" / "main.jsonl"
    registered.parent.mkdir()
    registered.write_text("registered\n")
    assert logs.find(tmp_path, "recent") is None
    assert logs.find(tmp_path, "recent", registered_only=True) is None
    assert not logs.history(tmp_path)
    registered.unlink()

    identities[11] = "boot:11:9001"
    assert launches.active()["runId"] == "older"
    assert logs.find(tmp_path, "recent") == ("recent", saved)


@pytest.mark.parametrize("started", [900.0, None])
def test_verified_registration_wins_over_legacy_pid(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, started: float | None
) -> None:
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(run_registry, "os", Mock(getpid=lambda: 77))
    monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: True)
    monkeypatch.setattr(process_lifecycle, "started_time", lambda pid: started)
    monkeypatch.setattr(process_lifecycle, "process_start_id", lambda pid: "boot:11:9000")
    monkeypatch.setattr(launches, "_reaped", {})
    monkeypatch.setattr(launches, "is_pid_alive", run_registry.is_pid_alive)
    monkeypatch.setattr(launches, "process_start_id", process_lifecycle.process_start_id)
    monkeypatch.setattr(launches, "launch_log", lambda: tmp_path / "launch.log")
    record = dict(pid=11, blueprint="demo", started_at="T1", process_start_id="boot:11:9000")
    monkeypatch.setattr(launches, "_record", record.copy)
    monkeypatch.setattr(launches, "_save", record.update)
    current = RunEntry("current", 11, "demo", "T1", str(tmp_path), process_start_id="boot:11:9000")
    stale = RunEntry("stale", 11, "demo", "T0", str(tmp_path / "gone"))
    current.save()
    stale.save()
    os.utime(stale.registry_path, (1000, 1000))
    saved = tmp_path / "logs" / stale.run_id / "main.jsonl"
    saved.parent.mkdir(parents=True)
    saved.write_text("saved")
    monkeypatch.setattr(logs, "LOG_DIR", saved.parent.parent)
    active = launches.active()
    assert active["runId"] == active["launch"]["runId"] == current.run_id
    assert launches.launch_for_run(stale) is None
    assert logs.find(tmp_path, stale.run_id) == (stale.run_id, saved)


def test_earlier_gateway_launch_survives_clock_step_but_not_reboot(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    boot_epoch, boot_id = 4500.0, "first"
    monkeypatch.setattr(launches, "_reaped", {})
    monkeypatch.setattr(launches, "is_pid_alive", lambda pid: pid == 11)
    monkeypatch.setattr(launches, "started_time", lambda pid: boot_epoch + 90)
    monkeypatch.setattr(launches, "process_start_id", lambda pid: f"{boot_id}:{pid}:9000")
    launch = {"pid": 11, "pid_started": 990.0, "process_start_id": "first:11:9000"}
    assert launches.is_launched_process(launch)
    boot_epoch, boot_id = 900.0, "second"
    assert not launches.is_launched_process(launch)


@pytest.mark.parametrize("saved, current", [(990.0, 1002.0), (None, None)])
def test_a_reused_pid_is_not_the_launch(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, saved: float | None, current: float | None
) -> None:
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(launches, "launch_file", lambda: tmp_path / "launch.json")
    monkeypatch.setattr(launches, "launch_log", lambda: tmp_path / "launch.log")
    monkeypatch.setattr(launches, "_reaped", {})
    monkeypatch.setattr(launches, "is_pid_alive", lambda pid: True)
    monkeypatch.setattr(launches, "started_time", lambda pid: current)
    monkeypatch.setattr(run_registry, "is_pid_alive", lambda pid: True)
    monkeypatch.setattr(process_lifecycle, "started_time", launches.started_time)
    launches._save({"blueprint": "demo", "started_at": "x", "pid": 22, "pid_started": saved})
    launch = launches.current_launch()
    assert launch is not None and launch["phase"] == "failed"

    # A different process has registered under the same PID since the launch failed.
    replacement = RunEntry("replacement", 22, "replacement", "T1", str(tmp_path / "logs"))
    replacement.save()
    active = launches.active()
    assert active["runId"] == replacement.run_id
    assert active["launch"]["phase"] == "failed"
    assert active["launch"]["runId"] is None
    assert launches.launch_for_run(replacement) is None


def test_shared_config_yaml_sets_the_namespace_connect_and_socket_but_not_a_runs_gossip(
    client: TestClient, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from experimental.gateway import events

    assert (events.resolve_namespace(), shared_config.shared_config().socket) == (None, None)
    (tmp_path / "dimos_home").mkdir(exist_ok=True)
    (tmp_path / "dimos_home" / "config.yaml").write_text(
        "zenoh: {namespace: desk1, connect: 'tcp/10.0.0.2:7447', gossip: false}\n"
        "dimos-gateway: {socket: /tmp/gw.sock}\ndesktop: {port: 5555}\n"
    )
    # read once: a config.yaml written after the first read changes nothing until a reload
    assert events.resolve_namespace() is None
    shared_config.shared_config.cache_clear()
    assert events.resolve_namespace() == "desk1"
    assert events.resolve_connect() == ["tcp/10.0.0.2:7447"]
    assert shared_config.shared_config().socket == "/tmp/gw.sock"
    app = {
        "home": str(tmp_path / "dimos_home"),
        "socket": "/tmp/app.sock",
        "zenohNamespace": "app1",
    }
    monkeypatch.setenv("DIMOS_APP", json.dumps(app))
    shared_config.shared_config.cache_clear()
    assert (events.resolve_namespace(), shared_config.shared_config().socket) == (
        "app1",
        "/tmp/app.sock",
    )
    # a run's gossip is its launch config's (Desktop puts zenoh.gossip there), not this file's
    client.post("/active/launch", json={"blueprint": "demo"})
    until(output_has(client, "gossip None"))


def scanned(state: State, monkeypatch: pytest.MonkeyPatch, stale: bool = False) -> None:
    """A listing and a finished scan in which `cam` scanned fine and `lidar`'s import timed out."""
    state.listed = [{"name": "demo", "kind": "builtin"}]
    cache = {
        "finished_at": "2026-01-01T12:00:00Z",
        "fingerprint": "old" if stale else state.scanner.current_fingerprint(),
        "results": {},
        "modules": {},
        "errors": ["module:lidar: timed out"],
        "names": {"blueprints": ["demo"], "modules": ["cam", "lidar"]},
    }
    monkeypatch.setattr(state.scanner, "cache", lambda: cache)


def test_an_unknown_name_is_refused_before_anything_is_spawned(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned(state, monkeypatch)
    monkeypatch.setattr(launches, "start", lambda *args: pytest.fail(f"spawned {args[1]}"))
    refused = client.post("/active/launch", json={"blueprint": "dmeo"})
    assert refused.status_code == 404 and "did you mean demo" in refused.json()["error"]
    assert client.post("/active/launch", json={"module": "cams"}).status_code == 404
    assert client.post("/active/exec", json={"args": ["nope"]}).status_code == 404


def test_known_names_are_the_listing_plus_the_registry_of_a_fresh_scan(
    state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert (
        active_routes.known_names(state) is None
    )  # never listed or scanned: the name is left to dimos
    scanned(state, monkeypatch, stale=True)
    assert active_routes.known_names(state) is None  # the checkout changed since the scan
    scanned(state, monkeypatch)
    # lidar's import timed out in the scan, and is still a name
    assert active_routes.known_names(state) == {"demo", "cam", "lidar"}
