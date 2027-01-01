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

import os
from pathlib import Path
import subprocess
import sys
from typing import Any

from fastapi.testclient import TestClient
import pytest
import yaml

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import GlobalConfig
from dimos.core.run_registry import RunEntry
from dimos.robot.all_blueprints import all_blueprints
from experimental.gateway import (
    annotations as annotation_file,
    catalog,
    constants,
    discovery,
    launches,
)
from experimental.gateway.__main__ import serve
from experimental.gateway.state import API_VERSION, ApiError, State

ARG = {
    "default": None,
    "description": None,
    "required": False,
    "secret": False,
    "base": False,
    "json_compatible": True,
}
CONFIG = {
    "name": "demo",
    "global": {"n_workers": {**ARG, "type": "int", "default": 2}},
    "modules": {
        "camera": {
            "class": "x.Camera",
            "args": {
                "fps": {**ARG, "type": "int", "default": 30},
                "api_key": {**ARG, "type": "str", "secret": True},
            },
        }
    },
}
REMOVED = [
    ("get", "/blueprints"),
    ("get", "/blueprints/demo"),
    ("post", "/blueprints/demo/args"),
    ("put", "/blueprints/demo/config"),
    ("get", "/robots"),
    ("get", "/global-config"),
    ("get", "/skills"),
    ("post", "/skills/call"),
    ("get", "/runs/skills"),
    ("get", "/catalog/skills"),
    ("get", "/runs/latest/log"),
    ("get", "/runs"),
    ("post", "/runs"),
    ("post", "/runs/stop"),
    ("post", "/runs/restart"),
    ("get", "/runs/rpcs"),
    ("get", "/runs/logs"),
    ("get", "/runs/log_hist"),
    ("get", "/config/global"),
    ("put", "/config/global"),
    ("get", "/config/blueprints/demo"),
    ("put", "/config/blueprints/demo"),
]


@pytest.fixture
def introspected(state: State, monkeypatch: pytest.MonkeyPatch) -> list[Any]:
    calls: list[Any] = []
    state.listed = [{"name": "demo", "kind": "builtin"}]

    async def fake(args: list[str], stdin: Any = None) -> Any:
        calls.append((args, stdin))
        if args[0] == "config":
            return CONFIG
        if args[0] == "blueprint":
            return {"name": args[1], "file": "x.py", "line": 3, "modules": []}
        raise AssertionError(f"unexpected introspection {args}")

    monkeypatch.setattr(state, "introspected", fake)
    return calls


def test_server_routes(client: TestClient, checkout: Path) -> None:
    assert client.get("/healthz").text == "ok"
    info = client.get("/info").json()
    assert {
        key: info[key] for key in ("dir", "found", "installed", "version", "api", "commit", "tag")
    } == {
        "dir": str(checkout),
        "found": True,
        "installed": True,
        "version": "0.0.14",
        "api": API_VERSION,
        "commit": None,
        "tag": None,
    }
    assert info["python"]
    assert info["paths"]["dimosDir"] == str(checkout)
    assert info["server"]["zenohNamespace"] == "ns"


def test_openapi_lists_the_routes(client: TestClient) -> None:
    routes = client.get("/openapi.json").json()["paths"]
    assert {"/active", "/active/modules", "/catalog/rpcs", "/catalog", "/catalog/config"} <= set(
        routes
    )
    slow = {path for path, methods in routes.items() if methods.get("get", {}).get("x-slow")}
    assert slow == {
        "/catalog/blueprints/{name}",
        "/catalog/blueprints/{name}/config",
        "/catalog/blueprints/{name}/graph",
        "/catalog/modules/{name}",
        "/catalog/modules/{name}/config",
        "/catalog/modules/{name}/base_usd",
        "/catalog/modules/{name}/hardware_files",
        "/catalog/modules/{name}/hardware_files/{path}",
    }
    assert not any(
        path.startswith(("/blueprints", "/skills", "/robots", "/global-config")) for path in routes
    )


@pytest.mark.parametrize(("method", "path"), REMOVED)
def test_the_old_routes_are_gone(client: TestClient, method: str, path: str) -> None:
    assert getattr(client, method)(path).status_code in (404, 405)


def test_global_config_is_its_schema_defaults_and_secret_names(client: TestClient) -> None:
    shown = client.get("/catalog/config").json()
    assert set(shown) == {"schema", "defaults", "secrets"}
    assert "robot_ip" in shown["schema"]["properties"]
    assert all(launches.is_secret_name(key) for key in shown["secrets"])


def test_a_blueprints_config_schema_is_global_and_module_fields(
    client: TestClient, introspected: list[Any]
) -> None:
    schema = client.get("/catalog/blueprints/demo/config").json()
    assert schema["global"]["n_workers"]["default"] == 2
    assert schema["modules"]["camera"]["args"]["api_key"]["secret"]


@pytest.mark.parametrize("name", ["unitree-go2-multi", "unitree-go2-multi-teleop"])
def test_multi_go2_catalog_loads_without_robot_ips(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    monkeypatch.delenv("ROBOT_IPS", raising=False)
    monkeypatch.setattr(state, "dimos_dir", DIMOS_PROJECT_ROOT)
    monkeypatch.setattr(state, "listed", [{"name": name, "kind": "builtin"}])

    detail = client.get(f"/catalog/blueprints/{name}")
    config = client.get(f"/catalog/blueprints/{name}/config")

    assert detail.status_code == 200, detail.text
    assert config.status_code == 200, config.text
    assert detail.json()["name"] == config.json()["name"] == name
    assert config.json()["global"]["robot_ips"]["default"] is None
    ip_setting = next(
        setting
        for setting in detail.json()["recommended_config"]
        if setting.get("global") == "robot_ips"
    )
    assert ip_setting["required"] is True


def test_a_blueprint_running_from_another_checkout_is_read_from_that_one(
    client: TestClient, state: State, home: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    branch = home / "dimos_branch"
    (branch / ".venv" / "bin").mkdir(parents=True)
    (branch / "pyproject.toml").write_text('[project]\nname = "dimos"\n')
    state.listed = [{"name": "demo", "kind": "builtin"}]
    read_from: list[Any] = []

    async def fake(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        read_from.append(source and source.checkout)
        if source is not None and "broken" in str(source.run_id):
            raise ApiError(500, "ImportError: no get_by_name")
        if args[0] == "config":
            return {**CONFIG, "name": args[1], "global": {} if source else CONFIG["global"]}
        stream = "lidar_with_robot" if source else "lidar"
        streams = [
            {"name": "lidar", "type": "x.PointCloud2", "direction": "in", "wire": stream}
            | {"topic": None}
        ]
        modules: list[dict[str, Any]] = [
            {"name": "mapper", "class": "x.Mapper", "doc": "", "summary": "", "streams": streams}
            | {"rpcs": [], "file": None, "line": None}
        ]
        return {"name": args[1], "file": None, "line": None, "modules": modules}

    monkeypatch.setattr(state, "introspected", fake)

    def wire_shown(name: str = "demo") -> tuple[str, Any, Any]:
        found = client.get(f"/catalog/blueprints/{name}?fields=modules,checkout,checkoutError")
        body = found.json()
        return body["modules"][0]["streams"][0]["wire"], body["checkout"], body["checkoutError"]

    def started_from(program: Path, run_id: str, blueprint: str = "demo") -> RunEntry:
        entry = RunEntry(
            run_id=run_id,
            pid=os.getpid(),
            blueprint=blueprint,
            started_at="2026-01-01T12:00:00+00:00",
            log_dir="/tmp/x",
            original_argv=[str(program), "run", blueprint],
        )
        entry.save()
        return entry

    assert wire_shown() == ("lidar", None, None)
    # a blueprint only a branch has is unknown until it runs from that branch
    assert client.get("/catalog/blueprints/branch-only").status_code == 404

    from_gateway = started_from(state.dimos_dir / ".venv" / "bin" / "dimos", "20260101-120000-demo")
    assert wire_shown() == ("lidar", None, None)
    from_gateway.remove()
    started_from(branch / ".venv" / "bin" / "dimos", "20260101-120001-demo")
    assert wire_shown() == ("lidar_with_robot", str(branch), None)
    assert read_from[-1] == branch
    assert client.get("/catalog/blueprints/demo/config").json()["global"] == {}

    only = started_from(branch / ".venv" / "bin" / "dimos", "20260101-120003-only", "branch-only")
    assert wire_shown("branch-only") == ("lidar_with_robot", str(branch), None)
    assert client.get("/catalog/blueprints/branch-only/config").json()["name"] == "branch-only"
    only.remove()
    assert client.get("/catalog/blueprints/branch-only").status_code == 404

    started_from(branch / ".venv" / "bin" / "dimos", "20260101-120002-broken")
    wire, checkout, error = wire_shown()
    assert (wire, checkout) == ("lidar", None) and "ImportError" in error


def test_a_bad_blueprint_name_is_refused(client: TestClient) -> None:
    assert client.get("/catalog/blueprints/-x").status_code == 400


def test_robots_list_their_blueprints_which_carry_the_annotations(client: TestClient) -> None:
    go2 = client.get("/catalog/robots").json()["robots"]["go2"]
    assert "unitree-go2" in go2["blueprints"]
    found = client.get("/catalog/blueprints?fields=blueprints.name,blueprints.recommended_config")
    unitree_go2 = next(
        blueprint for blueprint in found.json()["blueprints"] if blueprint["name"] == "unitree-go2"
    )
    assert set(unitree_go2) == {"name", "recommended_config"}
    assert any(setting["kind"] == "pick" for setting in unitree_go2["recommended_config"])


@pytest.mark.parametrize(
    ("name", "keys"),
    [
        ("go2-dds", ["go2dds.iface"]),
        ("go2-dds-mid360", ["go2dds.iface"]),
        ("go2-nav", ["go2dds.iface"]),
        ("go2-nav-l1", ["go2dds.iface"]),
        ("go2-nav-hosted", ["go2dds.iface"]),
        ("go2-nav-viewer", ["zenoh_connect"]),
        ("go2-nav-viewer-mesh", ["zenoh_connect"]),
        ("unitree-go2-keyboard-teleop", []),
        ("go2-sim-nav-episode", []),
    ],
)
def test_go2_launch_settings_match_the_blueprints_connection(
    client: TestClient, state: State, name: str, keys: list[str]
) -> None:
    state.listed = [{"name": name, "kind": "builtin"}]
    records = client.get("/catalog/blueprints").json()["blueprints"]
    record = next(record for record in records if record["name"] == name)
    assert [setting["key"] for setting in record["recommended_config"]] == keys


def test_annotations_name_registered_blueprints_and_real_fields() -> None:
    source = annotation_file.load()
    for robot_id, robot in source["robots"].items():
        for name, blueprint in robot["blueprints"].items():
            assert name in all_blueprints, f"{robot_id} lists {name}, which isn't registered"
            settings = [
                *blueprint.get("recommended_config", []),
                *robot.get("defaults", {}).get("recommended_config", []),
            ]
            for setting in settings:
                if "global" in setting:
                    assert setting["global"] in GlobalConfig.model_fields


def test_modules_name_described_abilities() -> None:
    abilities, modules = annotation_file.load_abilities()
    for ability_id, ability in abilities.items():
        assert ability.get("label") and ability.get("description"), (
            f"ability {ability_id} needs both"
        )
    for module, given in modules.items():
        assert given and set(given) <= set(abilities), f"module {module}: {given}"


def test_a_checkout_without_abilities_gets_the_gateways(tmp_path: Path) -> None:
    gateway_dir = tmp_path / "experimental" / "gateway"
    gateway_dir.mkdir(parents=True)
    (gateway_dir / "annotations.yaml").write_text("robots:\n  types: {}\n  robots: {}\n")
    notes = catalog.notes_for(tmp_path, [])
    assert notes["abilities"] == annotation_file.load_abilities()[0] and notes["module_abilities"]


def test_a_checkout_of_packages_has_its_annotations_in_the_application(tmp_path: Path) -> None:
    for folder, robot in (("packages/app/python/", "new"), ("", "old")):
        gateway_dir = tmp_path / folder / "experimental" / "gateway"
        gateway_dir.mkdir(parents=True)
        (gateway_dir / "annotations.yaml").write_text(
            f"robots:\n  types: {{}}\n  robots:\n    {robot}: {{name: A robot, blueprints: {{walk: {{}}}}}}\n"
        )
    assert list(catalog.notes_for(tmp_path, ["walk"])["robots"]) == ["new"]
    # a scan gives a blueprint the robot that the same file gives it
    scanner = discovery.Scanner(tmp_path, discovery.Jobs(), ["false"])
    scanner.blueprints = {"walk": {"name": "walk", "ref": "dimos.a.b:walk"}}
    assert scanner.finish()["walk"]["robot"] == "new"


def test_this_checkout_names_the_extra_that_has_a_missing_library() -> None:
    providers = discovery.providing_extras(DIMOS_PROJECT_ROOT)
    # Ultralytics is AGPL-3.0, so no requirement brings it
    assert providers("ultralytics") == ["dimos-models[yolo]"]
    assert providers("unitree_sdk2py") == ["dimos-unitree[dds]"]
    assert providers("bosdyn") == ["spot"]
    # a requirement of the application, and a package of the checkout: a plain sync has both
    assert providers("transformers") == [] and providers("dimos-models") == []
    (command,) = discovery.install_commands(DIMOS_PROJECT_ROOT, ["spot"], "uv")
    assert command[-4:] == ["--package", "app", "--extra", "spot"]


def test_a_blueprint_has_the_abilities_of_the_modules_it_runs() -> None:
    notes = {
        "robots": {},
        "abilities": {"mapping": {}, "loop-closure": {}, "arm-control": {}},
        "module_abilities": {"pgo-voxel-mapper": ["loop-closure", "mapping"]},
    }
    cache = {
        "results": {
            "go2-map": {
                "name": "go2-map",
                "modules": [
                    {"module": "pgo-voxel-mapper", "class": "x.Pgo"},
                    {"module": "cost-mapper", "class": "x.Cost"},
                ],
            }
        },
        "modules": {
            "pgo": {"name": "pgo-voxel-mapper", "class": "x.Pgo", "rpcs": []},
            "cost": {"name": "cost-mapper", "class": "x.Cost", "rpcs": []},
        },
    }
    found = catalog.blueprints([{"name": "go2-map"}], cache, notes)
    # in the order annotations.yaml lists abilities
    assert found[0]["abilities"] == ["mapping", "loop-closure"]
    by_name = {module["name"]: module["abilities"] for module in catalog.modules(cache, notes)}
    assert by_name == {"pgo-voxel-mapper": ["loop-closure", "mapping"], "cost-mapper": []}


def test_a_blueprint_with_modes_has_every_modes_abilities_and_each_option_its_own() -> None:
    notes = {
        "robots": {},
        "abilities": {"lidar-odometry": {}, "navigation": {}, "arm-control": {}},
        "module_abilities": {
            "fastlio": ["lidar-odometry"],
            "planner": ["navigation"],
            "arm": ["arm-control"],
        },
    }

    def module(name: str) -> dict[str, str]:
        return {"name": name, "class": f"x.{name}", "module": name}

    def option(value: str, modules: list[str], choices: list[Any] | None = None) -> dict[str, Any]:
        modules_added = [module(name) for name in modules]
        return {"value": value, "label": value, "description": None} | {
            "modules": modules_added,
            "choices": choices or [],
        }

    arm = {
        "id": "arm",
        "label": "arm",
        "description": None,
        "display": "checkbox",
        "default": "off",
    }
    arm["options"] = [option("off", []), option("on", ["arm"])]
    mode = {"id": "mode", "label": "mode", "description": None, "display": "buttons"}
    mode |= {"default": "coordinator"}
    mode["options"] = [option("coordinator", []), option("nav", ["planner"], [arm])]
    cache = {
        "results": {"r1pro": {"name": "r1pro", "modules": [module("fastlio")], "choices": [mode]}}
    }
    found = catalog.blueprints([{"name": "r1pro"}], cache, notes)[0]
    assert found["abilities"] == ["lidar-odometry", "navigation", "arm-control"]
    by_value = {
        option["value"]: option["abilities"]
        for choice in found["choices"]
        for picked in [choice]
        + [nested for parent_option in choice["options"] for nested in parent_option["choices"]]
        for option in picked["options"]
    }
    assert by_value == {
        "coordinator": [],
        "nav": ["navigation", "arm-control"],
        "off": [],
        "on": ["arm-control"],
    }


def test_every_registered_blueprint_is_annotated() -> None:
    source = annotation_file.load()
    annotated = {name for robot in source["robots"].values() for name in robot["blueprints"]}
    missing = sorted(
        name
        for name in all_blueprints
        if name not in annotated and not annotation_file.HIDDEN_NAME.search(name)
    )
    assert not missing, (
        f"add these to packages/app/python/experimental/gateway/annotations.yaml: {', '.join(missing)}"
    )


def test_dimos_yaml_declares_this_api_and_its_endpoints(client: TestClient) -> None:
    manifest = yaml.safe_load((DIMOS_PROJECT_ROOT / "dimos.yaml").read_text())
    routes = client.get("/openapi.json").json()["paths"]
    served = {
        f"{method.upper()} {path.lstrip('/')}" for path, ops in routes.items() for method in ops
    }
    declared = {
        f"{method.upper()} {path.lstrip('/')}"
        for path, ops in manifest["provides"]["paths"].items()
        for method in ops
    }
    assert declared == served
    # each operation's responses and the schemas they name are the app's own, as a running gateway (not pytest's) answers
    environment = {key: value for key, value in os.environ.items() if key != "PYTEST_VERSION"}
    check = [sys.executable, "-m", "experimental.gateway.provides", "--check"]
    rewrite = "python -m experimental.gateway.provides"
    assert subprocess.run(check, env=environment, cwd=DIMOS_PROJECT_ROOT).returncode == 0, rewrite


IMPORT_THE_GATEWAY = """
from importlib import import_module
from importlib.metadata import distributions
import pkgutil

import experimental.gateway
from experimental.gateway import launches, uploads

for module in pkgutil.walk_packages(experimental.gateway.__path__, "experimental.gateway."):
    if ".tests" not in module.name and not module.name.endswith("__main__"):
        import_module(module.name)
# what every launch calls
launches.launch_env_defaults()
# what every upload calls: it imports the cloud code of the application
try:
    uploads.check_path("/no-such-recording.mcap")
except uploads.ApiError:
    pass
print(*sorted(distribution.metadata["Name"].lower() for distribution in distributions()))
"""


@pytest.mark.self_hosted
def test_the_gateway_runs_in_the_environment_dimos_yaml_makes_for_it(tmp_path: Path) -> None:
    """Desktop's copy of dimos: `setup:` installs the `gateway` group alone, `start:` runs from the application's folder."""
    manifest = yaml.safe_load((DIMOS_PROJECT_ROOT / "dimos.yaml").read_text())
    folder = "packages/app/python"
    assert manifest["start"].startswith(f"cd {folder} && ")
    # with ROS on PYTHONPATH its packages would count as installed
    environment = {
        key: value
        for key, value in os.environ.items()
        if key not in ("PYTHONPATH", "VIRTUAL_ENV", "PYTEST_VERSION")
    }
    environment["UV_PROJECT_ENVIRONMENT"] = str(tmp_path / "venv")
    subprocess.run(
        manifest["setup"], shell=True, cwd=DIMOS_PROJECT_ROOT, env=environment, check=True
    )
    done = subprocess.run(
        [tmp_path / "venv" / "bin" / "python", "-c", IMPORT_THE_GATEWAY],
        cwd=DIMOS_PROJECT_ROOT / folder,
        env=environment,
        capture_output=True,
        text=True,
    )
    assert done.returncode == 0, done.stderr
    installed = set(done.stdout.split())
    assert {"dimos-core", "dimos-web"} <= installed
    # no package that the gateway does not import, and neither build of ONNX Runtime
    heavy = {"app", "torch", "onnxruntime", "onnxruntime-gpu", "rerun-sdk"}
    # dimos-web requires dimos-contracts
    wanted = {"dimos-core", "dimos-contracts", "dimos-web"}
    others = {name for name in installed if name.startswith("dimos-")} - wanted
    assert not (installed & heavy) and not others


def test_serve_refuses_a_socket_path_too_long_to_bind(tmp_path: Path) -> None:
    socket_path = tmp_path / ("s" * constants.UNIX_SOCKET_PATH_LIMIT) / "dimos-gateway.sock"
    with pytest.raises(SystemExit, match="dimos-gateway.socket"):
        serve(socket_path, tmp_path, None, constants.DEFAULT_HOST, False)
    assert not socket_path.parent.exists()
