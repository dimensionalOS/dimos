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

from __future__ import annotations

from importlib.machinery import ModuleSpec
from importlib.metadata import PackageNotFoundError
from pathlib import Path
import runpy
import shlex
import sys
from types import ModuleType
from unittest.mock import Mock

import packaging.markers as markers
import pytest
from typer.testing import CliRunner

from dimos import DIMOS_PROJECT_ROOT
from dimos.agents.agent import Agent
from dimos.agents.vlm_agent import VLMAgent
from dimos.cli.dimos import main, normalize_argv
from dimos.core import packages, run_registry
from dimos.core.coordination import module_coordinator
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import ModuleCoordinator, check_module_dependencies
from dimos.core.global_config import global_config
from dimos.core.module import ModuleBase
from dimos.experimental.robot.bosdyn.spot.effectors.high_level import SpotHighLevel
from dimos.experimental.security_demo.security_module import SecurityModule
from dimos.experimental.world_belief.worldbelief_module import WorldBeliefModule
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.mapping.experimental.mesh import MeshModule
from dimos.navigation.go2.loop_closure.module import PGOVoxelMapper
from dimos.perception.experimental.object_tracker import ObjectTracking
from dimos.perception.experimental.spatial_perception import SpatialMemory
from dimos.perception.experimental.spatial_vector_db import SpatialVectorDB
from dimos.perception.fiducial.marker_detection_stream_module import MarkerDetectionStreamModule
from dimos.robot.galaxea.r1pro.connection import R1ProConnection
from dimos.robot.galaxea.r1pro.head_cameras import HeadCameraInfo
from dimos.robot.manipulators.feetech.connection import FeetechConnection
from dimos.robot.manipulators.openyam.connection import OpenYamConnection
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnection
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.robot.unitree.go2.fleet_connection import Go2FleetConnection
from dimos.teleop.keyboard import keyboard_teleop_module
from dimos.utils import optional_dependencies
from dimos.visualization.rerun.bridge import RerunBridgeModule


@pytest.mark.parametrize(
    ("args", "missing", "provider"),
    [
        (["--replay", "run", "unitree-go2"], "gtsam", "dimos-navigation[pgo]"),
        (
            [
                "--zenoh-mode",
                "peer",
                "--zenoh-connect",
                "tcp/127.0.0.1:1",
                "--zenoh-connect-timeout",
                "0",
                "--no-zenoh-scouting",
                "--replay",
                "run",
                "go2-nav-viewer-mesh",
            ],
            "warp",
            "dimos-mapping[mesh]",
        ),
        (["run", "agent"], "langchain", "dimos-agents"),
        (["run", "vlm-agent"], "langchain", "dimos-agents"),
        (["run", "spatial-memory"], "chromadb", "dimos-perception[spatial-memory]"),
        (["run", "coordinator-flowbase"], "portal", "dimos-robots"),
        (["run", "keyboard-teleop-module"], "pygame", "dimos-teleop"),
        (["run", "g1-whole-body-connection"], "unitree_sdk2py", "dimos-unitree[dds]"),
        (["run", "websocket-vis-module"], "socketio", "dimos-web"),
        (["run", "spot"], "bosdyn", "app[spot]"),
        (["run", "spot-record"], "bosdyn", "app[spot]"),
    ],
)
def test_run_reports_missing_extra_before_allocating_workers(
    monkeypatch: pytest.MonkeyPatch, args: list[str], missing: str, provider: str
) -> None:
    monkeypatch.setattr(
        optional_dependencies, "distribution", Mock(side_effect=PackageNotFoundError)
    )
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    monkeypatch.setitem(sys.modules, missing, None)
    allocation = Mock(side_effect=SystemExit(99))
    monkeypatch.setattr(run_registry, "cleanup_stale", allocation)

    result = CliRunner().invoke(main, normalize_argv(["dimos", "--viewer", "none", *args])[1:])

    assert result.exit_code == 1, result.output
    assert f"Missing {missing!r}" in result.output
    assert provider in result.output
    allocation.assert_not_called()


@pytest.mark.parametrize("installed", [False, True])
def test_missing_extra_respects_checkout_and_installed_markers(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, installed: bool
) -> None:
    checkout = tmp_path / "my checkout"
    if installed:
        metadata = tmp_path / "dimos_navigation-0.1.0.dist-info"
        metadata.mkdir()
        (metadata / "METADATA").write_text(
            "Name: dimos-navigation\nVersion: 0.1.0\nProvides-Extra: pgo\n"
            'Requires-Dist: gtsam-extended; extra == "pgo" and python_full_version >= "3.11"\n'
        )
        monkeypatch.syspath_prepend(tmp_path)
    else:
        manifest = Path("packages/dimos-navigation/python/pyproject.toml")
        (checkout / manifest).parent.mkdir(parents=True)
        (checkout / manifest).write_bytes((DIMOS_PROJECT_ROOT / manifest).read_bytes())
        monkeypatch.setattr(
            optional_dependencies, "distribution", Mock(side_effect=PackageNotFoundError)
        )
    monkeypatch.setattr(optional_dependencies, "DIMOS_PROJECT_ROOT", checkout)
    monkeypatch.setattr(packages, "IS_CHECKOUT", True)
    monkeypatch.setattr(packages, "DIMOS_PROJECT_ROOT", checkout)
    monkeypatch.setitem(sys.modules, "gtsam", None)
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    env = markers.default_environment()
    env["sys_platform"] = "linux"
    env["platform_machine"] = "x86_64"
    env["python_version"] = "3.10"
    env["python_full_version"] = "3.10.12"
    monkeypatch.setattr(markers, "default_environment", env.copy)
    with pytest.raises(
        optional_dependencies.MissingExtraError, match="no compatible build"
    ) as incompatible:
        PGOVoxelMapper.check_dependencies()
    assert "dimos-navigation[pgo]" in str(incompatible.value)
    assert "gtsam-extended" in str(incompatible.value)
    assert 'python_full_version >= "3.11"' in str(incompatible.value)
    assert "extra ==" not in str(incompatible.value)

    env["python_version"] = "3.12"
    env["python_full_version"] = "3.12.0"
    with pytest.raises(
        optional_dependencies.MissingExtraError, match=r"Install 'dimos-navigation\[pgo\]'"
    ) as compatible:
        PGOVoxelMapper.check_dependencies()
    command = str(compatible.value).split("`")[1]
    assert shlex.split(command) == [
        "uv",
        "sync",
        "--project",
        str(checkout),
        "--package",
        "dimos-navigation",
        "--extra",
        "pgo",
        "--inexact",
    ]

    if not installed:
        return
    monkeypatch.setattr(packages, "IS_CHECKOUT", False)
    monkeypatch.setattr(
        packages,
        "installed_version",
        lambda distribution_name: "0.1.0" if distribution_name == packages.CORE else None,
    )
    with pytest.raises(
        optional_dependencies.MissingExtraError,
        match=r"pip install 'dimos-navigation\[pgo\]==0\.1\.0'",
    ):
        PGOVoxelMapper.check_dependencies()


@pytest.mark.parametrize(
    ("module", "present", "missing", "provider"),
    [
        (Agent, ("langchain",), "langchain_openai", "dimos-agents"),
        (MeshModule, ("warp",), "torch", "dimos-mapping[mesh]"),
        (G1WholeBodyConnection, ("unitree_sdk2py",), "cyclonedds", "dimos-unitree[dds]"),
        (
            SpatialMemory,
            ("chromadb", "onnxruntime"),
            "tokenizers",
            "dimos-perception[spatial-memory]",
        ),
        (SpatialMemory, ("chromadb", "onnxruntime", "tokenizers"), "cv2", "dimos-perception"),
        (ObjectTracking, (), "cv2", "dimos-perception"),
        (WebcamModule, (), "cv2", "dimos-hardware"),
        (MarkerDetectionStreamModule, (), "cv2", "dimos-perception"),
        (MarkerDetectionStreamModule, ("cv2",), "cv2.aruco", "dimos-perception"),
        (HeadCameraInfo, (), "cv2", "dimos-robots"),
        (RerunBridgeModule, (), "rerun", "dimos-visualization"),
    ],
)
def test_missing_integration_names_its_provider(
    monkeypatch: pytest.MonkeyPatch,
    module: type[ModuleBase],
    present: tuple[str, ...],
    missing: str,
    provider: str,
) -> None:
    monkeypatch.setattr(
        optional_dependencies, "distribution", Mock(side_effect=PackageNotFoundError)
    )
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    for name in present:
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    monkeypatch.setitem(sys.modules, missing, None)
    with pytest.raises(optional_dependencies.MissingExtraError, match=missing) as failure:
        module.check_dependencies()
    assert provider in str(failure.value)


@pytest.mark.parametrize(
    ("module", "options", "simulation", "missing", "provider"),
    [
        (FeetechConnection, {"left_serial_port": "left"}, "", "scservo_sdk", "dimos-arms[feetech]"),
        (
            FeetechConnection,
            {"right_serial_port": "right", "mock_positions": {}},
            "mujoco",
            "scservo_sdk",
            "dimos-arms[feetech]",
        ),
        (WorldBeliefModule, {}, "", "ultralytics", "dimos-models[yolo]"),
        (SecurityModule, {}, "", "ultralytics", "dimos-models[yolo]"),
        (OpenYamConnection, {}, "", "onnxruntime", "dimos-control[onnx]"),
        (GO2Connection, {}, "mujoco", "onnxruntime", "dimos-unitree[onnx]"),
        (GO2Connection, {"ip": "mujoco"}, "", "onnxruntime", "dimos-unitree[onnx]"),
        (Go2FleetConnection, {"ips": ["mujoco"]}, "", "onnxruntime", "dimos-unitree[onnx]"),
    ],
)
def test_preflight_checks_active_startup_dependencies(
    monkeypatch: pytest.MonkeyPatch,
    module: type[ModuleBase],
    options: dict[str, object],
    simulation: str,
    missing: str,
    provider: str,
) -> None:
    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "simulation", simulation)
    monkeypatch.setattr(global_config, "robot_ip", None)
    monkeypatch.setattr(
        optional_dependencies, "distribution", Mock(side_effect=PackageNotFoundError)
    )
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    monkeypatch.setitem(sys.modules, missing, None)
    blueprint = module.blueprint(**options)
    check_module_dependencies(blueprint.disabled_modules(module))
    with pytest.raises(ImportError) as failure:
        check_module_dependencies(blueprint)
    assert provider in str(failure.value)

    present = ModuleType(missing)
    present.__spec__ = ModuleSpec(missing, loader=None)
    monkeypatch.setitem(sys.modules, missing, present)
    check_module_dependencies(blueprint)


def test_go2_preflight_uses_build_settings(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "onnxruntime", None)
    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "simulation", "")
    blueprint = GO2Connection.blueprint(ip="hardware")
    allocation = Mock(side_effect=AssertionError("allocated coordinator before preflight"))
    monkeypatch.setattr(ModuleCoordinator, "__init__", allocation)

    with pytest.raises(ImportError, match="onnxruntime"):
        ModuleCoordinator.build(blueprint.global_config(simulation="mujoco"))
    assert global_config.simulation == ""

    monkeypatch.setattr(global_config, "simulation", "mujoco")
    check_module_dependencies(blueprint.global_config(simulation=""))


def test_go2_load_preserves_unset_globals(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "onnxruntime", None)
    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "simulation", "")
    blueprint = GO2Connection.blueprint(ip="hardware")
    parsed = BlueprintConfigParser(blueprint).parse(environ={}, overrides={"g": {"replay": False}})
    # Loading clears replay but must retain the coordinator's simulation setting.
    running = global_config.model_copy(update={"simulation": "mujoco", "replay": True})
    coordinator = Mock(_global_config=running)
    validation = Mock(side_effect=AssertionError("advanced past dependency check"))
    monkeypatch.setattr(module_coordinator, "_validate_module_configs", validation)

    with pytest.raises(ImportError, match="onnxruntime"):
        ModuleCoordinator._load_blueprint(coordinator, blueprint, parsed)
    assert running.replay


def test_go2_fleet_checks_secondary_before_build_and_load(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "onnxruntime", None)
    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "simulation", "")
    monkeypatch.setattr(global_config, "robot_ip", None)
    bare = Go2FleetConnection.blueprint(ips=["192.0.2.1", " mujoco "])
    allocation = Mock(side_effect=AssertionError("allocated coordinator before preflight"))
    monkeypatch.setattr(ModuleCoordinator, "__init__", allocation)
    with pytest.raises(ImportError, match="onnxruntime"):
        ModuleCoordinator.build(bare)

    fleet = Go2FleetConnection.blueprint()
    parsed = BlueprintConfigParser(fleet).parse(
        ["--go2fleetconnection.ips", '["192.0.2.1", " mujoco "]'], environ={}
    )
    # A parsed build and a live coordinator both have replay off, even if the process does not.
    coordinator = Mock(_global_config=global_config.model_copy())
    monkeypatch.setattr(global_config, "replay", True)
    with pytest.raises(ImportError, match="onnxruntime"):
        check_module_dependencies(fleet, parsed)

    validation = Mock(side_effect=AssertionError("advanced past dependency check"))
    monkeypatch.setattr(module_coordinator, "_validate_module_configs", validation)
    with pytest.raises(ImportError, match="onnxruntime"):
        ModuleCoordinator._load_blueprint(coordinator, fleet, parsed)


def test_preflight_skips_unused_arm_and_go2_dependencies(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setitem(sys.modules, "scservo_sdk", None)
    monkeypatch.setitem(sys.modules, "onnxruntime", None)
    FeetechConnection.check_dependencies(mock_positions={}, left_serial_port="  ")
    OpenYamConnection.check_dependencies(use_rl_policy=False)
    OpenYamConnection.check_dependencies(teach=True)
    OpenYamConnection.check_dependencies(config_writes=True)

    monkeypatch.setattr(global_config, "replay", False)
    monkeypatch.setattr(global_config, "simulation", "")
    GO2Connection.check_dependencies(ip="hardware")
    monkeypatch.setattr(global_config, "simulation", "dimsim")
    GO2Connection.check_dependencies(ip=None)
    monkeypatch.setattr(global_config, "simulation", "mujoco")
    GO2Connection.check_dependencies(ip="mock")
    monkeypatch.setattr(global_config, "replay", True)
    GO2Connection.check_dependencies(ip="mujoco")


@pytest.mark.parametrize(
    ("module", "present"),
    [(WebcamModule, ("cv2",)), (MarkerDetectionStreamModule, ("cv2", "cv2.aruco"))],
)
def test_opencv_preflight_accepts_disabled_or_satisfied_modules(
    monkeypatch: pytest.MonkeyPatch, module: type[ModuleBase], present: tuple[str, ...]
) -> None:
    blueprint = module.blueprint()
    monkeypatch.setitem(sys.modules, "cv2", None)
    monkeypatch.setitem(sys.modules, "cv2.aruco", None)
    check_module_dependencies(blueprint.disabled_modules(module))

    for name in present:
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    check_module_dependencies(blueprint)


@pytest.mark.parametrize(
    "missing", ["bosdyn.client", "bosdyn.client.lease", "bosdyn.api.image_pb2", "bosdyn.util"]
)
def test_partial_spot_sdk_needs_the_private_app_extra(
    monkeypatch: pytest.MonkeyPatch, missing: str
) -> None:
    monkeypatch.setattr(
        optional_dependencies, "distribution", Mock(side_effect=PackageNotFoundError)
    )
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    for name in ("bosdyn", "bosdyn.api", *SpotHighLevel.required_imports):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    monkeypatch.setitem(sys.modules, missing, None)
    monkeypatch.setattr(packages, "IS_CHECKOUT", True)
    with pytest.raises(optional_dependencies.MissingExtraError) as failure:
        SpotHighLevel.check_dependencies()
    assert f"Missing {missing!r}" in str(failure.value)
    assert "--package app --extra spot --inexact" in str(failure.value)

    monkeypatch.setattr(packages, "IS_CHECKOUT", False)
    with pytest.raises(optional_dependencies.MissingExtraError) as packaged:
        SpotHighLevel.check_dependencies()
    assert "app[spot]" in str(packaged.value) and "checkout" in str(packaged.value)
    assert "pip install" not in str(packaged.value)


def test_r1_pro_checks_vendor_messages_with_ros_present(monkeypatch: pytest.MonkeyPatch) -> None:
    for name in R1ProConnection.required_imports:
        parent = name.partition(".")[0]
        monkeypatch.setitem(sys.modules, parent, ModuleType(parent))
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    monkeypatch.setitem(sys.modules, "hdas_msg.msg", None)
    monkeypatch.setattr(optional_dependencies, "packages_distributions", dict)
    with pytest.raises(ImportError, match=r"hdas_msg.msg.*ROS 2.*Galaxea"):
        R1ProConnection.check_dependencies()


def test_keyboard_reports_unusable_pygame(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    (tmp_path / "pygame.py").write_text("raise ImportError('missing SDL library')\n")
    monkeypatch.syspath_prepend(tmp_path)
    monkeypatch.delitem(sys.modules, "pygame", raising=False)
    module = runpy.run_path(keyboard_teleop_module.__file__)
    with pytest.raises(ImportError, match="missing SDL library"):
        module["KeyboardTeleopModule"].check_dependencies()


def test_spatial_memory_uses_injected_or_in_memory_database(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setitem(sys.modules, "chromadb", None)

    with pytest.raises(ImportError, match="chromadb"):
        SpatialMemory.check_dependencies(db_path=None)
    client = Mock()
    SpatialMemory.check_dependencies(chroma_client=client)
    db = SpatialVectorDB(chroma_client=client, visual_memory=object())
    assert db.client is client


@pytest.mark.parametrize(
    ("module", "options", "missing"),
    [
        (VLMAgent, {}, "langchain_openai"),
        (VLMAgent, {"model": "anthropic:local-example"}, "langchain_anthropic"),
        (Agent, {"model": "anthropic:local-example"}, "langchain_anthropic"),
    ],
)
def test_agent_checks_selected_integration(
    monkeypatch: pytest.MonkeyPatch, module: type[ModuleBase], options: dict[str, str], missing: str
) -> None:
    monkeypatch.setitem(sys.modules, missing, None)
    with pytest.raises(ImportError, match=missing.replace("_", "-")):
        module.check_dependencies(**options)


def test_agent_fixture_playback_skips_providers_but_requires_langchain(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.delenv("RECORD", raising=False)
    monkeypatch.setitem(sys.modules, "langchain_openai", None)
    Agent.check_dependencies(model_fixture="responses.json", model="unused:example")
    monkeypatch.setenv("RECORD", "1")
    with pytest.raises(ImportError, match="langchain_openai"):
        Agent.check_dependencies(model_fixture="responses.json")
    monkeypatch.delenv("RECORD")
    monkeypatch.setitem(sys.modules, "langchain", None)
    with pytest.raises(ImportError, match="langchain"):
        Agent.check_dependencies(model_fixture="responses.json")
