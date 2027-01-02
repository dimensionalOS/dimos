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
import base64
from io import StringIO
import json
from pathlib import Path
import subprocess
import sys
from typing import Any, Literal

from pydantic import BaseModel, Field, TypeAdapter
import pytest
from pytest_mock import MockerFixture

from dimos.agents.annotation import skill
from dimos.control.coordinator import ControlCoordinator, ControlCoordinatorConfig, TaskConfig
from dimos.core import global_config as global_config_module
from dimos.core.coordination import blueprints
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.global_config import GlobalConfig
from dimos.core.module import Module, ModuleConfig
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.core.transport import LCMTransport, ZenohTransport
from dimos.hardware.hardware_module import (
    HardwareModule,
    HardwareModuleConfig,
    native_hardware_module,
)
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.protocol.pubsub.impl.zenohpubsub import Topic as ZenohTopic
from dimos.robot import get_all_blueprints
from dimos.robot.assets.model import UsdModel
from dimos.utils import data
from experimental.gateway import introspect, responses
from experimental.gateway.introspect import (
    Cache,
    IntrospectError,
    blueprint_modules,
    field_args,
    is_secret_name,
    module_args,
    rpcs,
    run_child,
    spec_topic,
    targets,
)
from experimental.gateway.launches import module_flags


def test_a_failed_import_names_the_dimos_package_or_the_library(
    mocker: MockerFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    # dimos-models is installed here. Make it look as in an install without the extra.
    mocker.patch("dimos.core.packages.installed_version", return_value=None)
    mocker.patch("dimos.core.packages.find_spec", return_value=None)
    models = ModuleNotFoundError("No module named 'dimos.models'", name="dimos.models.vl.create")
    assert introspect.missing_module(models) == "dimos-models"

    failed_load = RuntimeError("the blueprint did not load")
    failed_load.__cause__ = ModuleNotFoundError("No module named 'xarm'", name="xarm.wrapper")
    assert introspect.missing_module(failed_load) == "xarm"
    assert introspect.missing_module(ValueError("no import failed")) is None

    # A checkout from before the packages cannot name one.
    monkeypatch.setitem(sys.modules, "dimos.core.packages", None)
    assert introspect.missing_module(models) == "dimos"


def test_spec_topic_reads_lcm_and_zenoh_specs() -> None:
    assert spec_topic(LCMTransport.spec("/cmd_vel", Twist)) == "/cmd_vel"
    assert (
        spec_topic(ZenohTransport.spec(ZenohTopic("dimos/head_left_color", Twist)))
        == "/head_left_color"
    )


class LeftCamera(Module):
    jpeg_out: Out[Twist]


class RightCamera(Module):
    jpeg_out: Out[Twist]


def test_remapped_streams_show_their_wired_topic() -> None:
    blueprint = (
        autoconnect(LeftCamera.blueprint(), RightCamera.blueprint())
        .solidify()
        .remappings(
            [
                (LeftCamera, "jpeg_out", "head_left_color"),
                (RightCamera, "jpeg_out", "head_right_color"),
            ]
        )
        .transports(
            {
                ("head_left_color", Twist): ZenohTransport.spec(
                    ZenohTopic("dimos/head_left_color", Twist)
                )
            }
        )
    )
    streams = {
        (module["name"], stream["name"]): stream
        for module in blueprint_modules(blueprint, {})
        for stream in module["streams"]
    }
    left = streams["leftcamera", "jpeg_out"]
    assert (left["wire"], left["topic"]) == ("head_left_color", "/head_left_color")
    assert streams["rightcamera", "jpeg_out"]["topic"] == "/head_right_color"


class Dog(Module):
    @rpc
    def bark(self, times: int = 2) -> str:
        return "woof" * times

    @skill
    def trick(self, name: Literal["sit", "jump"]) -> str:
        """Do a trick."""
        return name


def test_config_from_a_checkout_where_autoconnect_returns_a_concrete_blueprint(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    dog = Dog.blueprint()
    monkeypatch.setattr(get_all_blueprints, "get_by_name", lambda name: dog)
    monkeypatch.setattr(blueprints, "autoconnect", lambda part: part)
    assert list(introspect.config("demo")["modules"]) == ["dog"]


def test_a_modules_own_rpcs_are_listed_with_a_skill_flag() -> None:
    found = {record["name"]: record for record in rpcs(Dog)}
    assert set(found) == {"bark", "trick"}  # not every Module's start, stop, ...
    assert (
        not found["bark"]["skill"]
        and found["trick"]["skill"]
        and found["trick"]["doc"] == "Do a trick."
    )
    assert found["bark"]["params"] == [
        {"name": "times", "type": "int", "default": "2", "required": False, "choices": None}
    ]
    assert found["trick"]["params"][0]["required"] and found["trick"]["params"][0]["choices"] == [
        "sit",
        "jump",
    ]


@pytest.mark.parametrize("provider", [None, "list_modes"])
def test_parameter_response_accepts_cached_and_dynamic_choices(provider: str | None) -> None:
    parameter = {
        "name": "mode",
        "type": "str",
        "default": None,
        "required": True,
        "choices": None,
        **({"choices_from": provider} if provider else {}),
    }
    assert TypeAdapter(responses.Param).validate_python(parameter) == parameter


def test_the_cache_shares_a_computation_and_drops_expired_ones() -> None:
    cache, computed = Cache(), []

    async def compute() -> int:
        computed.append(1)
        await asyncio.sleep(0.01)
        return len(computed)

    async def scenario() -> None:
        assert await asyncio.gather(*(cache.get("a", 60, compute) for _ in range(3))) == [1, 1, 1]
        await cache.get("b", 0, compute)
        await cache.get("c", 60, compute)

    asyncio.run(scenario())
    assert len(computed) == 3
    assert set(cache.entries) == {"a", "c"}


def test_another_checkout_is_introspected_with_this_file_and_its_own_dimos(tmp_path: Path) -> None:
    # a branch checkout with no gateway in it: its own dimos must be the one imported
    robot = tmp_path / "dimos" / "robot"
    robot.mkdir(parents=True)
    (tmp_path / "dimos" / "__init__.py").write_text("")
    (robot / "__init__.py").write_text("")
    (robot / "get_all_blueprints.py").write_text(
        "def get_by_name(name):\n    raise LookupError(f'{name} from the branch checkout')\n"
    )
    with pytest.raises(IntrospectError, match="r1pro-nav from the branch checkout"):
        asyncio.run(run_child(tmp_path, ["blueprint", "r1pro-nav"], python=sys.executable))


def test_a_checkout_with_an_older_gateway_of_its_own_is_introspected_with_this_one(
    tmp_path: Path,
) -> None:
    # Desktop runs a pinned copy of the gateway against the user's checkout, which may hold an older gateway (an
    # untracked experimental/gateway/ on a dev branch): neither its introspect.py nor its helpers may be the ones run
    robot = tmp_path / "dimos" / "robot"
    robot.mkdir(parents=True)
    (tmp_path / "dimos" / "__init__.py").write_text("")
    (robot / "__init__.py").write_text("")
    (robot / "get_all_blueprints.py").write_text(
        "def get_by_name(name):\n    raise LookupError(f'{name} from the branch checkout')\n"
    )
    old = tmp_path / "experimental" / "gateway"
    old.mkdir(parents=True)
    for helper in ("introspect.py", "constants.py", "launches.py", "store.py"):
        (old / helper).write_text("raise SystemExit('the checkout\\'s own older gateway ran')\n")
    with pytest.raises(IntrospectError, match="r1pro-nav from the branch checkout"):
        asyncio.run(run_child(tmp_path, ["blueprint", "r1pro-nav"]))


def test_a_blueprints_source_is_found_without_importing_its_missing_dependencies(
    tmp_path: Path,
) -> None:
    # an R1 checkout lists unitree-go2 without the go2 packages installed: its source must still be found
    robot = tmp_path / "dimos" / "robot"
    (robot / "go2").mkdir(parents=True)
    for package in (tmp_path / "dimos", robot, robot / "go2"):
        (package / "__init__.py").write_text("")
    # a file is reported from the root that the checkout's own dimos names
    (tmp_path / "dimos" / "constants.py").write_text(
        "from pathlib import Path\n\nDIMOS_PROJECT_ROOT = Path(__file__).parents[1]\n"
    )
    (robot / "go2" / "blueprints.py").write_text(
        "import not_installed_here\n\n\nclass Go2Connection: ...\n\n\ngo2 = Go2Connection\n"
    )
    (robot / "all_blueprints.py").write_text(
        "all_blueprints = {'unitree-go2': 'dimos.robot.go2.blueprints:go2'}\n"
        "all_modules = {'go2-connection': 'dimos.robot.go2.blueprints.Go2Connection'}\n"
    )
    for name, line in (("unitree-go2", 7), ("go2-connection", 4)):
        found = asyncio.run(run_child(tmp_path, ["source", name], python=sys.executable))
        assert found == {"name": name, "file": "dimos/robot/go2/blueprints.py", "line": line}


def test_the_child_gets_the_gateways_helpers_and_nothing_else_of_its_checkout(
    tmp_path: Path,
) -> None:
    # dimos.cloud is in the folder that holds this gateway. Without the installed packages (-S),
    # only that folder on the path would make it importable.
    script = tmp_path / "script.py"
    script.write_text(
        "import importlib.util\n"
        "from experimental.gateway import constants\n"
        "print(importlib.util.find_spec('dimos') is None)\n"
    )
    python, *run = introspect.foreign_command(sys.executable)
    done = subprocess.run(
        [python, "-S", *run[:-1], str(script)], cwd=tmp_path, capture_output=True, text=True
    )
    assert done.stdout.strip() == "True", done.stderr


class SceneConfig(ModuleConfig):
    scene: Path = Field(default_factory=lambda: data.LfsPath("arm/scene.xml"))


class Scene(Module):
    config: SceneConfig


def test_scene_paths_stay_lazy_when_reading_and_editing_config(mocker: MockerFixture) -> None:
    fetch = mocker.patch.object(data, "get_data", side_effect=AssertionError("asset read"))
    scene = Scene.blueprint(scene=data.LfsPath("arm/grasp.xml"))
    mocker.patch.object(get_all_blueprints, "get_by_name", return_value=scene)

    field = introspect.config("scene")["modules"]["scene"]["args"]["scene"]
    assert (field["default"], field["value"], field["json_compatible"]) == (
        "arm/scene.xml",
        "arm/grasp.xml",
        True,
    )
    flags = module_flags({"scene": {"scene": "custom.xml"}})
    parsed = BlueprintConfigParser(scene).parse(flags, environ={})
    assert parsed.module_kwargs("scene")["scene"] == Path("custom.xml")
    fetch.assert_not_called()


def test_task_config_shows_nested_model_assets_offline(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    fetch = mocker.patch.object(data, "get_data", side_effect=AssertionError("asset read"))
    task = TaskConfig(name="policy", params={"model_path": data.LfsPath("groot")})
    blueprint = ControlCoordinator.blueprint(tasks=[task])
    mocker.patch.object(get_all_blueprints, "get_by_name", return_value=blueprint)

    fields = introspect.config("policy")["modules"][ControlCoordinator.name]["args"]
    assert fields["tasks"]["value"][0]["params"] == {"model_path": "groot"}
    assert not fields["tasks"]["json_compatible"]
    assert fields["tick_rate"]["json_compatible"]
    flags = module_flags({ControlCoordinator.name: {"tick_rate": 99}})
    kwargs = (
        BlueprintConfigParser(blueprint)
        .parse(flags, environ={})
        .module_kwargs(ControlCoordinator.name)
    )
    config = ControlCoordinatorConfig(**kwargs)
    assert config.tick_rate == 99
    path = config.tasks[0].params["model_path"]
    fetch.assert_not_called()
    asset = tmp_path / "model"
    asset.write_text("weights")
    fetch.side_effect = None
    fetch.return_value = asset
    assert path.read_text() == "weights"
    fetch.assert_called_once_with("groot")


class NeedsArgsConfig(ModuleConfig):
    rate_hz: float = 1.0


class NeedsArgs(Module):
    config: NeedsArgsConfig

    @classmethod
    def blueprint(cls, **kwargs):  # type: ignore[no-untyped-def, override]
        return super().blueprint(**{"must": kwargs["must"]})


def test_config_fields_are_read_without_launches_and_its_newer_dimos_imports(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # a checkout older than this gateway lacks what launches.py imports from dimos (DIM-630: every config was a 500)
    monkeypatch.setitem(sys.modules, "experimental.gateway.launches", None)
    args = field_args(NeedsArgsConfig.model_fields, set())
    assert args["rate_hz"]["default"] == 1.0
    assert args["rate_hz"]["secret"] is False


def test_a_module_whose_blueprint_needs_arguments_still_lists_its_config() -> None:
    assert "rate_hz" in module_args(NeedsArgs)


class AuthOptions(BaseModel):
    api_key: str = ""
    region: str = "west"


class RecursiveOptions(BaseModel):
    # the whole annotation is quoted: Python 3.10 leaves a string inside list[...] unresolved
    children: "list[RecursiveOptions]" = Field(default_factory=list)
    region: str = "west"


class CatalogConfig(ModuleConfig):
    auth: AuthOptions = Field(default_factory=AuthOptions)
    profiles: list[AuthOptions] = Field(default_factory=list)
    credentials: dict[str, Any] = Field(default_factory=dict)
    defaults: list[dict[str, str]] = Field(default_factory=lambda: [{"token": "example"}])
    tree: RecursiveOptions = Field(default_factory=RecursiveOptions)


class CatalogModule(Module):
    config: CatalogConfig


def test_catalog_marks_nested_secret_types_and_values() -> None:
    args = field_args(
        CatalogConfig.model_fields,
        set(),
        {"credentials": {"ServiceA": {"api-key": "example", "region": "west"}}},
    )

    assert {
        name: args[name]["secret"]
        for name in ("auth", "profiles", "credentials", "defaults", "tree")
    } == {
        "auth": True,
        "profiles": True,
        "credentials": True,
        "defaults": True,
        "tree": False,
    }


@pytest.mark.parametrize("path", ["auth.api_key", "api-key", "auth_token.value"])
def test_secret_names_include_nested_parents_and_hyphenated_keys(path: str) -> None:
    assert is_secret_name(path)


def test_parser_targets_distinguish_nested_models_from_atomic_collections(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    blueprint = CatalogModule.blueprint().namespace("robot0")
    monkeypatch.setattr(get_all_blueprints, "get_by_name", lambda name: blueprint)

    paths = targets("catalog")

    assert set(paths["robot0/catalogmodule"]) - set(ModuleConfig.model_fields) == {
        "auth.api_key",
        "auth.region",
        "profiles",
        "credentials",
        "defaults",
        "tree.children",
        "tree.region",
    }
    assert "robot_ip" in paths["g"]


def test_targets_apply_launch_globals_before_selecting_blueprint(
    monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("SIMULATION", "")
    monkeypatch.setenv("REPLAY", "true")
    monkeypatch.setenv("ROBOT_IPS", "192.0.2.1")
    settings = GlobalConfig(_env_file=None)
    monkeypatch.setattr(global_config_module, "global_config", settings)
    blueprints = {"": Dog.blueprint(), "mujoco": CatalogModule.blueprint()}

    def configured_blueprint(name: str):
        return blueprints[settings.simulation]

    monkeypatch.setattr(get_all_blueprints, "get_by_name", configured_blueprint)
    monkeypatch.setattr(
        sys,
        "stdin",
        StringIO(
            json.dumps(
                {"global": {"simulation": "mujoco", "replay": None, "robot_ips": "192.0.2.2"}}
            )
        ),
    )
    emit = mocker.patch.object(introspect, "emit")

    introspect.main(["targets", "catalog"])

    paths = emit.call_args.args[0]
    assert "auth.api_key" in paths["catalogmodule"]
    assert "dog" not in paths
    assert settings.replay is True
    assert settings.processed_robot_ips == ("192.0.2.2",)


class PlainNativeConfig(NativeModuleConfig):
    executable: str = "true"


class PlainNative(NativeModule):
    config: PlainNativeConfig


class CameraConfig(NativeModuleConfig, HardwareModuleConfig):
    executable: str = "true"


@native_hardware_module
class NativeCamera(NativeModule):
    config: CameraConfig


class PythonCamera(HardwareModule):
    config: HardwareModuleConfig


class Lidar(TfModule):
    config: TfModuleConfig


@pytest.mark.parametrize(
    "cls, traits",
    [
        (Dog, []),
        (PlainNative, []),
        (Lidar, ["tf"]),
        (PythonCamera, ["tf", "hardware"]),
        # the same names, in the same order, as the native launch line's traits
        (NativeCamera, ["tf", "hardware"]),
    ],
)
def test_a_module_lists_its_traits(cls: type, traits: list[str]) -> None:
    assert introspect.module_record(cls.__name__, cls)["traits"] == traits


def test_a_native_module_says_how_it_builds_and_whether_its_binary_is_there(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr("dimos.core.native_module.get_project_root", lambda: tmp_path)

    class BuiltConfig(NativeModuleConfig):
        executable: str = "result/bin/lidar"
        source_dir: str | None = "native/lidar"
        build_command: str | None = "nix build .#lidar"

    class Built(NativeModule):
        config: BuiltConfig

    expected = {
        "command": "nix build .#lidar",
        "cwd": str(tmp_path / "native" / "lidar"),
        "executable": str(tmp_path / "native" / "lidar" / "result" / "bin" / "lidar"),
        "built": False,
    }
    assert introspect.native_build(Built) == expected
    binary = Path(expected["executable"])
    binary.parent.mkdir(parents=True)
    binary.write_bytes(b"\x7fELF")
    assert introspect.native_build(Built) == {**expected, "built": True}
    assert introspect.native_build(Dog) is None


def test_a_hardware_module_serves_its_default_usd_and_only_the_files_it_names(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    pytest.importorskip("pxr")
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "hull.obj").write_bytes(b"v 0 0 0\n")
    (tmp_path / "secret.txt").write_text("not named by the USD")
    robot = tmp_path / "robot.usda"
    robot.write_text(
        '#usda 1.0\n(\n    defaultPrim = "robot"\n)\n\ndef Xform "robot"\n{\n'
        '    def Mesh "hull" (\n        assetInfo = {\n'
        "            asset identifier = @meshes/hull.obj@\n        }\n    )\n    {\n    }\n}\n"
    )

    class RobotConfig(HardwareModuleConfig):
        usd: UsdModel = UsdModel.from_file(robot)

    class Robot(HardwareModule):
        config: RobotConfig

    monkeypatch.setattr(introspect, "module_class", lambda name: (name, Robot))
    base = introspect.base_usd("robot")
    assert base["filesDir"] == "files" and "@files/hull.obj@" in base["usd"]
    outside = ("files/../secret.txt", "../secret.txt", str(tmp_path / "secret.txt"))
    served = introspect.hardware_files("robot", "files/hull.obj", *outside)["files"]
    assert base64.b64decode(served.pop("files/hull.obj")) == b"v 0 0 0\n"
    assert served == dict.fromkeys(outside)
