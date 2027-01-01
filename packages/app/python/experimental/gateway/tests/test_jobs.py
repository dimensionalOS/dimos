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

import base64
from collections.abc import Callable
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

from fastapi.testclient import TestClient
import pytest
from pytest_mock import MockerFixture

from experimental.gateway import catalog, constants, discovery, introspect
from experimental.gateway.state import State

FAKE_SCAN = """
import json, os, sys
request = json.loads(sys.stdin.read() or "null") or {{}}
def emit(value):
    print("\\n{marker}" + json.dumps(value), flush=True)
names = request.get("blueprints")
if names is None:
    names = json.loads(os.environ.get("FAKE_SCAN_NAMES", '["good", "crashes", "missing"]'))
    emit({{"kind": "names", "blueprints": names, "modules": ["cam"]}})
for name in names:
    emit({{"kind": "start", "name": name}})
    if name == "crashes":
        os._exit(3)
    ok = name == "good"
    emit({{"kind": "blueprint", "name": name, "ref": "dimos.robot.unitree.go2.x:" + name, "builtin": True,
          "importable": ok, "optional_dependency": False, "import_error": None if ok else "ModuleNotFoundError: x",
          "missing_module": None if ok else "unitree_sdk2py", "doc": "",
          "modules": [{{"name": "cam", "class": "x.Cam", "module": "cam", "streams": []}}] if ok else []}})
    if name == "dies_after":
        os._exit(3)
    if ok and request.get("modules") == []:
        emit({{"kind": "module", "name": "cam", "class": "x.Cam", "doc": "A rescanned camera.", "inputs": [],
              "outputs": [], "rpcs": [{{"name": "snap", "doc": "", "params": [], "return_type": None, "skill": True}}]}})
for name in request.get("modules", ["cam"]):
    emit({{"kind": "start", "name": "module:" + name}})
    emit({{"kind": "module", "name": name, "class": "x.Cam", "doc": "A camera.", "inputs": [], "outputs": [],
          "rpcs": [{{"name": "snap", "doc": "", "params": [], "return_type": None, "skill": True}}]}})
emit({{"kind": "end"}})
"""


def until(check: Callable[[], bool], seconds: float = 60.0) -> None:
    deadline = time.monotonic() + seconds
    while not check():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.05)


@pytest.fixture
def scanned(state: State, tmp_path: Path) -> State:
    script = tmp_path / "fake_scan.py"
    script.write_text(FAKE_SCAN.format(marker=introspect.MARKER))
    state.scanner.command = [sys.executable, str(script)]
    return state


def test_the_scan_survives_a_restart_and_says_when_the_checkout_changed(
    client: TestClient, scanned: State
) -> None:
    checkout = scanned.dimos_dir
    subprocess.run(["git", "init", "-q", str(checkout)], check=True)
    # as in a real checkout: the scan's child, run under coverage in CI, writes .coverage.* where it runs
    (checkout / ".gitignore").write_text(".coverage*\n")
    (checkout / "blueprint.py").write_text("x = 1\n")
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    job = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])

    later = discovery.Scanner(checkout, scanned.jobs, ["false"])
    assert catalog.modules(later.cache())[0]["name"] == "cam"
    assert later.snapshot()["scanned"] and not later.snapshot()["stale"]
    (checkout / "blueprint.py").write_text("x = 2\n")
    after = discovery.Scanner(checkout, scanned.jobs, ["false"])
    assert after.snapshot()["stale"] and catalog.modules(after.cache())[0]["name"] == "cam"


def test_the_fingerprint_notices_a_second_edit_of_a_modified_file(tmp_path: Path) -> None:
    def git(*args: str) -> None:
        identity = ("-c", "user.name=t", "-c", "user.email=t@t", "-c", "commit.gpgsign=false")
        subprocess.run(["git", "-C", str(tmp_path), *identity, *args], check=True)

    git("init", "-q")
    source = tmp_path / "blueprint.py"
    source.write_text("x = 1\n")
    git("add", "blueprint.py")
    git("commit", "-q", "--no-verify", "-m", "first")
    # git status then starts with ` M blueprint.py`, whose leading space is part of the line
    source.write_text("x = 2\n")
    edited = discovery.fingerprint(tmp_path)
    source.write_text("x = 3\n")
    assert discovery.fingerprint(tmp_path) != edited


def test_a_child_dying_right_after_a_record_still_scans_the_rest(
    client: TestClient, scanned: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("FAKE_SCAN_NAMES", '["dies_after", "good", "missing"]')
    scanned.listed = [
        {"name": name, "kind": "builtin"} for name in ("dies_after", "good", "missing")
    ]
    job = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    assert client.get(f"/jobs/{job}").json()["ok"]
    assert set(scanned.scanner.cache()["results"]) == {"dies_after", "good", "missing"}


@pytest.mark.parametrize(
    ("path", "program", "error"),
    [
        (
            "/catalog/scan",
            f'print({introspect.MARKER!r} + \'{{"error":"cannot read registry"}}\')',
            "cannot read registry",
        ),
        (
            "/catalog/scan/blueprints/good",
            "raise SystemExit('checkout unavailable')",
            "exit 1): checkout unavailable",
        ),
        ("/catalog/scan", "pass", "scanner exited before reporting completion (exit 0)"),
    ],
)
def test_a_failed_scan_keeps_the_previous_catalog(
    client: TestClient,
    scanned: State,
    monkeypatch: pytest.MonkeyPatch,
    path: str,
    program: str,
    error: str,
) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    first = client.post(path).json()["job"]
    until(lambda: client.get(f"/jobs/{first}").json()["done"])
    assert client.get(f"/jobs/{first}").json()["ok"]
    before = client.get("/catalog/modules").json()["modules"]
    assert [module["name"] for module in before] == ["cam"]
    cache_file = discovery.saved_scan_file(scanned.dimos_dir)
    saved = cache_file.read_bytes()
    monkeypatch.setattr(scanned.scanner, "command", [sys.executable, "-c", program])

    second = client.post(path).json()["job"]
    until(lambda: client.get(f"/jobs/{second}").json()["done"])

    result = client.get(f"/jobs/{second}").json()
    assert result["ok"] is False and error in result["error"]
    assert client.get("/catalog/modules").json()["modules"] == before
    assert cache_file.read_bytes() == saved


def test_a_bad_checkout_fails_the_scan_job_and_keeps_the_catalog(
    client: TestClient, scanned: State
) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    first = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{first}").json()["done"])
    saved = discovery.saved_scan_file(scanned.dimos_dir).read_bytes()
    project = scanned.dimos_dir / "pyproject.toml"
    original = project.read_bytes()
    project.write_text('project = ["dimos"]')

    second = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{second}").json()["done"])
    failed = client.get(f"/jobs/{second}").json()
    assert failed["ok"] is False and "project" in failed["error"]
    assert client.get("/catalog/blueprints").json()["scan"]["state"] == "failed"
    assert discovery.saved_scan_file(scanned.dimos_dir).read_bytes() == saved

    project.write_bytes(original)
    retry = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{retry}").json()["done"])
    assert client.get(f"/jobs/{retry}").json()["ok"]


def test_a_scan_takes_its_per_blueprint_timeout_from_the_request(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def no_scan(job: discovery.Job) -> None:
        job.finish(True, None)

    monkeypatch.setattr(state.scanner, "scan", no_scan)
    job = client.post("/catalog/scan").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    assert state.scanner.item_timeout_s == constants.SCAN_ITEM_TIMEOUT_S
    job = client.post("/catalog/scan?timeout=5").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    assert state.scanner.item_timeout_s == 5


def test_the_catalog_answers_from_its_cache_and_only_a_scan_changes_it(
    client: TestClient, scanned: State, sent: list[Any]
) -> None:
    (scanned.dimos_dir / "pyproject.toml").write_text(
        '[project]\nname = "dimos"\n[project.optional-dependencies]\nunitree-dds = ["unitree-sdk2py"]\n'
    )
    scanned.listed = [
        {"name": name, "kind": "builtin"} for name in ("good", "crashes", "missing", "other")
    ]
    never = client.get("/catalog").json()
    assert never["modules"] == [] and never["scan"]["scanned"] is False and never["scan"]["stale"]
    assert client.get("/catalog/blueprints").json()["scan"]["state"] == "idle"
    assert scanned.scanner.task is None
    response = client.post("/catalog/scan")
    assert response.status_code == 202
    job = response.json()["job"]
    assert client.post("/catalog/scan").json()["job"] == job
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    status = client.get(f"/jobs/{job}").json()
    assert status["ok"] and status["kind"] == "scan"
    assert status["progress"] == {"done": 3, "total": 3, "current": None}
    assert any("exit 3" in line for line in status["lines"])
    answer = client.get("/catalog/blueprints").json()
    scan = answer["scan"]
    assert {key: scan[key] for key in ("job", "state", "scanned", "stale", "finished_at")} == {
        "job": job,
        "state": "idle",
        "scanned": True,
        "stale": False,
        "finished_at": status["finished_at"],
    }
    assert 0 <= scan["age_seconds"] < 60
    found = {blueprint["name"]: blueprint for blueprint in answer["blueprints"]}
    assert found["good"]["robot"] == "go2" and found["good"]["modules"] == ["cam"]
    assert found["good"]["scanned_at"] == status["finished_at"]
    assert "exit 3" in found["crashes"]["import_error"]
    assert found["missing"]["suggested_extras"] == ["unitree-dds"]
    assert found["other"]["importable"] is None and found["other"]["scanned_at"] is None
    catalog = client.get("/catalog").json()
    assert [blueprint["name"] for blueprint in catalog["blueprints"]] == [
        "good",
        "crashes",
        "missing",
        "other",
    ]
    assert catalog["modules"][0]["blueprints"] == ["good"] and "go2" in catalog["robots"]
    assert catalog["modules"][0]["rpcs"] == ["snap"] and catalog["modules"][0]["robots"] == ["go2"]
    assert (
        catalog["rpcs"][0]["module"] == "cam"
        and catalog["rpcs"][0]["skill"]
        and catalog["scan"]["scanned"]
    )
    assert any(error.startswith("blueprint missing: ") for error in catalog["errors"])
    one = client.get("/catalog?module=x.Cam").json()
    assert [module["name"] for module in one["modules"]] == ["cam"] and [
        rpc["name"] for rpc in one["rpcs"]
    ] == ["snap"]
    assert client.get("/catalog?module=nope").json()["modules"] == []
    good_only = client.get("/catalog?blueprint=good").json()
    assert [blueprint["name"] for blueprint in good_only["blueprints"]] == ["good"] and [
        module["name"] for module in good_only["modules"]
    ] == ["cam"]
    assert "stale" in good_only["scan"] and "age_seconds" in good_only["scan"]
    assert client.get("/catalog?blueprint=nope").json()["modules"] == []
    names = client.get("/catalog/blueprints?fields=blueprints.name").json()
    assert {blueprint["name"] for blueprint in names["blueprints"]} == set(found)
    assert (
        all(blueprint.keys() == {"name"} for blueprint in names["blueprints"]) and "scan" in names
    )
    picked = client.get("/catalog?fields=modules.name,robots.name").json()
    assert set(picked) == {"modules", "robots", "scan"} and picked["modules"] == [{"name": "cam"}]
    assert picked["robots"]["go2"] == {"name": "Unitree Go2"}
    unknown = client.get("/catalog/blueprints?fields=blueprints.nmae")
    assert unknown.status_code == 400 and "blueprints.nmae" in unknown.json()["error"]
    assert client.get("/catalog/modules").json()["modules"][0]["name"] == "cam"
    assert (
        client.get("/catalog/rpcs?namespace=robot0").json()["rpcs"][0]["rpc"] == "robot0/cam/snap"
    )
    assert client.get("/catalog/rpcs/cam/snap").json()["module"] == "cam"
    assert client.get("/catalog/rpcs/cam/nope").status_code == 404
    assert client.get("/catalog/modules/nope").status_code == 404
    assert client.get("/catalog/msgs/sensor_msgs.Image").json() == {
        "name": "sensor_msgs.Image",
        "definition": None,
    }
    scanned.blueprints_changed(["new"], [])
    assert client.get("/catalog").json()["modules"]
    assert (
        "ns/dimos/events/blueprints",
        {"type": "blueprints", "added": ["new"], "removed": []},
    ) in sent
    again = client.post("/catalog/scan").json()["job"]
    assert again != job
    during = client.get("/catalog").json()
    assert during["modules"] and during["scan"]["state"] in ("scanning", "idle")


def test_the_blueprints_are_the_served_checkouts_before_its_first_listing(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    # the gateway's own process has only the packages it imports, so its names are not the checkout's
    async def child(dimos_dir: Path, args: list[str], *rest: Any, **named: Any) -> Any:
        assert (dimos_dir, args) == (state.dimos_dir, ["list"])
        return {"blueprints": [{"name": "served", "kind": "builtin", "ref": "x.y:served"}]}

    monkeypatch.setattr(introspect, "run_child", child)
    assert state.listed is None
    found = client.get("/catalog/blueprints").json()["blueprints"]
    assert [(blueprint["name"], blueprint["ref"]) for blueprint in found] == [
        ("served", "x.y:served")
    ]


def test_catalog_switches_to_the_new_checkout_environment(
    client: TestClient, state: State, mocker: MockerFixture
) -> None:
    child = mocker.patch.object(
        introspect,
        "run_child",
        side_effect=[
            {"blueprints": [{"name": "gateway", "kind": "builtin"}]},
            {"blueprints": [{"name": "checkout", "kind": "builtin"}]},
        ],
    )
    url = "/catalog/blueprints?fields=blueprints.name"
    assert client.get(url).json()["blueprints"] == [{"name": "gateway"}]
    (state.dimos_dir / ".venv/bin/python").touch()
    for _ in range(2):
        assert client.get(url).json()["blueprints"] == [{"name": "checkout"}]
    assert child.call_count == 2


def test_a_first_listing_that_fails_is_an_error_and_not_an_empty_catalog(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def child(dimos_dir: Path, args: list[str], *rest: Any, **named: Any) -> Any:
        raise introspect.IntrospectError("the registry does not import")

    monkeypatch.setattr(introspect, "run_child", child)
    answer = client.get("/catalog/blueprints")
    assert answer.status_code == 500 and "does not import" in answer.json()["error"]


def test_a_scan_runs_in_the_environment_the_checkout_has_when_it_starts(state: State) -> None:
    assert state.scanner.child_command()[0] == sys.executable
    python = state.dimos_dir / ".venv" / "bin" / "python"
    python.touch()
    assert state.scanner.child_command()[0] == str(python)


def test_extras_status_from_pyproject(tmp_path: Path) -> None:
    (tmp_path / "pyproject.toml").write_text(
        '[project]\nname = "dimos"\nversion = "1"\n[project.optional-dependencies]\n'
        'sim = ["mujoco>=3"]\nall = ["dimos[sim]", "torch"]\n'
    )
    probe = {"environment": {}, "packages": {"mujoco": "3.1", "torch": "2.0"}}
    status = {extra["name"]: extra for extra in discovery.extras_status(tmp_path, probe)}
    assert status["sim"]["installed"] and status["all"]["includes"] == ["sim"]
    missing = {
        extra["name"]: extra for extra in discovery.extras_status(tmp_path, {"packages": {}})
    }
    assert missing["all"]["missing"] == ["torch", "mujoco"]


def test_a_checkout_of_packages_has_the_extras_of_its_packages(
    client: TestClient, split_checkout: Path
) -> None:
    info = client.get("/info").json()
    assert (info["found"], info["installed"], info["version"]) == (True, True, "2")
    assert discovery.is_checkout(split_checkout)
    # the application's by their bare names, as the extras of dimos were before the packages
    assert list(discovery.declared(split_checkout, {})) == ["spot", "yolo", "dimos-models[yolo]"]
    probe = {"environment": {}, "packages": {"ultralytics": "8.4", "dimos-models": "2"}}
    status = {extra["name"]: extra for extra in discovery.extras_status(split_checkout, probe)}
    assert status["yolo"]["includes"] == ["dimos-models[yolo]"] and status["yolo"]["installed"]
    assert status["spot"]["missing"] == ["bosdyn-client"]
    missing = discovery.extras_status(split_checkout, {"packages": {}})
    assert {extra["name"]: extra["missing"] for extra in missing}["yolo"] == [
        "dimos-models",
        "ultralytics",
    ]


def test_included_extra_checks_the_package_version_and_marker(split_checkout: Path) -> None:
    project = split_checkout / "packages/app/python/pyproject.toml"
    project.write_text(project.read_text().replace('==2"', "==2; sys_platform == 'linux'\""))
    for platform, expected in (("linux", ["dimos-models", "ultralytics"]), ("darwin", [])):
        probe = {"environment": {"sys_platform": platform}, "packages": {"dimos-models": "1"}}
        status = {extra["name"]: extra for extra in discovery.extras_status(split_checkout, probe)}
        assert status["yolo"]["missing"] == expected


def test_an_extra_installs_into_the_package_that_has_it(split_checkout: Path) -> None:
    sync = ["uv", "sync", "--locked", "--inexact", "--no-progress", "--no-default-groups"]
    # one sync for each package: together, the application would get the extra of that name of the other package too
    assert discovery.install_commands(
        split_checkout, ["spot", "dimos-models[yolo]", "yolo"], "uv"
    ) == [
        [*sync, "--package", "app", "--extra", "spot", "--extra", "yolo"],
        [*sync, "--package", "dimos-models", "--extra", "yolo"],
    ]


def test_installed_packages_give_their_extras_by_name(tmp_path: Path) -> None:
    unitree = {"requires": ["numpy", 'cyclonedds>=11; extra == "dds"'], "extras": ["dds"]}
    old = {"requires": ['mujoco>=3; extra == "sim"'], "extras": ["sim"]}
    probe = {"dimos": {"dimos-unitree": unitree, "dimos": old}}
    assert discovery.declared(tmp_path, probe) == {
        "dimos-unitree[dds]": ['cyclonedds>=11; extra == "dds"'],
        "sim": ['mujoco>=3; extra == "sim"'],
    }
    (command,) = discovery.install_commands(tmp_path, ["sim", "dimos-unitree[dds]"], "uv")
    assert command[-2:] == ["dimos[sim]", "dimos-unitree[dds]"]
    status = {extra["name"]: extra for extra in discovery.extras_status(tmp_path, probe)}
    assert status["dimos-unitree[dds]"]["missing"] == ["cyclonedds"]
    assert not status["dimos-unitree[dds]"]["installed"]


def test_extras_install_runs_as_a_job(
    client: TestClient, state: State, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (state.dimos_dir / "pyproject.toml").write_text(
        '[project]\nname = "dimos"\nversion = "1"\n[project.optional-dependencies]\nsim = ["mujoco"]\n'
    )
    (state.dimos_dir / "uv.lock").write_text("version = 1\n")
    uv = tmp_path / "uv"
    uv.write_text('#!/bin/sh\necho installing "$@"\n')
    uv.chmod(0o755)
    monkeypatch.setattr(discovery, "find_uv", lambda: str(uv))

    async def packages(args: list[str], stdin: Any = None) -> Any:
        return {"python": sys.executable, "environment": {}, "packages": {}}

    monkeypatch.setattr(state, "introspected", packages)
    assert client.post("/extras/install", json={"extras": ["nope"]}).status_code == 400
    started = client.post("/extras/install", json={"extras": ["sim"]})
    assert started.status_code == 202
    job = started.json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    log = client.get(f"/jobs/{job}").json()
    assert log["ok"] and any("--extra sim" in line for line in log["lines"])
    assert client.get(f"/jobs/{job}").json()["progress"] is None
    assert client.get("/jobs/none").status_code == 404


def test_docs_search_opens_the_docs_site_on_the_query(client: TestClient, checkout: Path) -> None:
    assert client.get("/docs/search?q=x", follow_redirects=False).status_code == 404
    (checkout / "mkdocs.yml").write_text("site_url: https://docs.example/\n")
    answer = client.get("/docs/search?q=go2 blueprint", follow_redirects=False)
    assert answer.status_code == 307
    assert answer.headers["location"] == "https://docs.example/?q=go2%20blueprint"


def test_one_blueprint_rescans_without_a_full_scan(client: TestClient, scanned: State) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}, {"name": "missing", "kind": "builtin"}]
    assert client.post("/catalog/scan/blueprints/nope").status_code == 404
    job = client.post("/catalog/scan/blueprints/good").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    assert client.get(f"/jobs/{job}").json()["ok"]
    found = {
        blueprint["name"]: blueprint
        for blueprint in client.get("/catalog/blueprints").json()["blueprints"]
    }
    assert found["good"]["importable"] and found["good"]["scanned_at"]
    assert found["missing"]["importable"] is None
    scan = client.get("/catalog").json()
    assert scan["scan"]["scanned"] is False and scan["modules"][0]["doc"] == "A rescanned camera."


def test_a_module_answers_with_its_methods_and_config(
    client: TestClient, scanned: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    job = client.post("/catalog/scan/blueprints/good").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])

    async def fake(args: list[str], stdin: Any = None) -> Any:
        assert args[1] == "x.Cam"
        if args[0] == "module_config":
            return {"name": "cam", "class": "x.Cam", "args": {}}
        return {"rpcs": [], "file": "x.py", "line": 1}

    monkeypatch.setattr(scanned, "introspected", fake)
    cam = client.get("/catalog/modules/x.Cam").json()
    assert cam["name"] == "cam" and cam["blueprints"] == ["good"] and cam["file"] == "x.py"
    assert client.get("/catalog/modules/cam/config").json()["class"] == "x.Cam"
    cache = scanned.scanner.cache()
    assert cache is not None
    cache["modules"]["x.f.<locals>.Cam"] = {
        **cache["modules"]["x.Cam"],
        "name": "Cam",
        "class": "x.f.<locals>.Cam",
    }
    assert client.get("/catalog/modules/Cam").status_code == 404


def test_only_a_hardware_module_serves_its_usd_and_files(
    client: TestClient, scanned: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    job = client.post("/catalog/scan/blueprints/good").json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])

    async def fake(args: list[str], stdin: Any = None) -> Any:
        if args[0] == "base_usd":
            return {"usd": "#usda 1.0", "filesDir": "files"}
        return {
            "files": {
                path: base64.b64encode(b"v 0 0 0").decode() if path == "files/hull.obj" else None
                for path in args[2:]
            }
        }

    monkeypatch.setattr(scanned, "introspected", fake)
    assert client.get("/catalog/modules/cam/base_usd").status_code == 404
    assert client.get("/catalog/modules/cam/hardware_files/files/hull.obj").status_code == 404
    cache = scanned.scanner.cache()
    assert cache is not None
    cache["modules"]["x.Cam"]["traits"] = ["tf", "hardware"]
    assert client.get("/catalog/modules/cam/base_usd").json() == {
        "usd": "#usda 1.0",
        "filesDir": "files",
    }
    assert client.get("/catalog/modules/cam/hardware_files/files/hull.obj").content == b"v 0 0 0"
    assert client.get("/catalog/modules/cam/hardware_files/files/other.obj").status_code == 404
    both = client.get(
        "/catalog/modules/cam/hardware_files",
        params={"path": ["files/hull.obj", "files/other.obj"]},
    ).json()
    assert both == {
        "files": {"files/hull.obj": base64.b64encode(b"v 0 0 0").decode(), "files/other.obj": None}
    }


def test_only_the_latest_finished_job_of_each_kind_is_kept() -> None:
    jobs = discovery.Jobs()
    first, second = jobs.add("one", "scan", []), jobs.add("two", "scan", [])
    other, running = jobs.add("three", "install", []), jobs.add("four", "scan", [])
    for job in (first, second, other):
        job.finish(True)
    assert jobs.get(first.id) is None
    assert jobs.get(second.id) is second and jobs.get(other.id) is other
    assert jobs.get(running.id) is running


def test_a_rescan_forgets_what_was_introspected(
    client: TestClient, scanned: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    scanned.listed = [{"name": "good", "kind": "builtin"}]
    probes: list[list[str]] = []

    async def probe(dimos_dir: Path, args: list[str], *rest: Any, **options: Any) -> Any:
        probes.append(args)
        return {"name": "good", "global": {}, "modules": {}}

    monkeypatch.setattr(introspect, "run_child", probe)
    config = "/catalog/blueprints/good/config"
    assert client.get(config).status_code == 200
    client.get(config)
    assert len(probes) == 1

    def probes_after(scan: str) -> int:
        job = client.post(scan).json()["job"]
        until(lambda: client.get(f"/jobs/{job}").json()["done"])
        client.get(config)
        return len(probes)

    assert probes_after("/catalog/scan/blueprints/good") == 2
    assert probes_after("/catalog/scan") == 3


def test_a_changed_checkout_forgets_what_was_introspected(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    subprocess.run(["git", "init", "-q", str(state.dimos_dir)], check=True)
    source = state.dimos_dir / "blueprint.py"
    source.write_text("x = 1\n")
    state.listed = [{"name": "good", "kind": "builtin"}]
    # every read looks at the checkout again
    monkeypatch.setattr(constants, "FINGERPRINT_CACHE_S", 0.0)
    probes: list[list[str]] = []

    async def probe(dimos_dir: Path, args: list[str], *rest: Any, **options: Any) -> Any:
        probes.append(args)
        return {"name": "good", "global": {}, "modules": {}}

    monkeypatch.setattr(introspect, "run_child", probe)
    config = "/catalog/blueprints/good/config"
    assert client.get(config).status_code == 200
    client.get(config)
    assert len(probes) == 1
    source.write_text("x = 2\n")
    client.get(config)
    client.get(config)
    assert len(probes) == 2


def test_an_extras_install_forgets_the_cached_package_probe(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    (state.dimos_dir / "pyproject.toml").write_text(
        '[project]\nname = "dimos"\n[project.optional-dependencies]\nsim = ["mujoco"]\n'
    )
    probes: list[list[str]] = []

    async def probe(dimos_dir: Path, args: list[str], *rest: Any, **options: Any) -> Any:
        probes.append(args)
        return {"python": sys.executable, "environment": {}, "packages": {}}

    monkeypatch.setattr(introspect, "run_child", probe)
    monkeypatch.setattr(discovery, "find_uv", lambda: "uv")
    monkeypatch.setattr(
        discovery, "install_commands", lambda *args: [[sys.executable, "-c", "pass"]] * 2
    )
    assert client.get("/extras").status_code == 200
    assert client.get("/extras").status_code == 200
    assert len(probes) == 1
    # without an environment in the folder the install would go to the gateway's own
    assert client.post("/extras/install", json={"extras": ["sim"]}).status_code == 409
    (state.dimos_dir / ".venv" / "bin" / "python").touch()
    job = client.post("/extras/install", json={"extras": ["sim"]}).json()["job"]
    until(lambda: client.get(f"/jobs/{job}").json()["done"])
    log = client.get(f"/jobs/{job}").json()
    assert log["ok"] and len([line for line in log["lines"] if line.startswith("$ ")]) == 2
    client.get("/extras")
    assert len(probes) == 2
