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

"""The composition serves everything a blueprint stores: a field or operation dimos adds fails here until it's served or excluded."""

from __future__ import annotations

import dataclasses
import enum
from functools import partial
import json
from pathlib import Path
from typing import Any, Protocol

from fastapi.testclient import TestClient
import pytest
import yaml

from dimos.core.coordination import blueprints
from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out, TransportSpec
from dimos.core.transport import LCMTransport
from dimos.protocol.service.system_configurator.base import SystemConfigurator
from dimos.spec.utils import Spec
from experimental.gateway import constants
from experimental.gateway.composition import (
    FIELDS,
    NOT_SERIALIZED,
    UnsupportedError,
    composition,
    tagged,
    to_yaml,
)
from experimental.gateway.state import State

# every BlueprintProtocol method, each a call the serializer writes on a node
OPERATIONS = (
    "remappings",
    "namespace",
    "transports",
    "global_config",
    "disabled_modules",
    "hosted",
    "requirements",
    "configurators",
)

CLASSES = {
    **{name: getattr(blueprints, name) for name in FIELDS if hasattr(blueprints, name)},
    "TransportSpec": TransportSpec,
}


def test_every_stored_field_is_served_or_excluded_with_a_reason() -> None:
    assert set(CLASSES) == set(FIELDS)
    for name, cls in CLASSES.items():
        stored = {field.name for field in dataclasses.fields(cls)}
        excluded = {field for owner, field in NOT_SERIALIZED if owner == name}
        assert stored == set(FIELDS[name]) | excluded, name


def test_every_blueprint_operation_is_served() -> None:
    methods = {
        name
        for name, member in vars(blueprints.BlueprintProtocol).items()
        if callable(member) and not name.startswith("_")
    }
    assert methods == set(OPERATIONS)


class SnapSpec(Spec, Protocol):
    def snap(self) -> int: ...


class CameraConfig(ModuleConfig):
    mode: str = "photo"
    api_key: str = "default-secret"
    calibration: Path = Path("calib.yaml")


class Camera(Module):
    config: CameraConfig
    image: Out[int]
    tf: Out[str]


class Viewer(Module):
    image: In[int]
    _snapper: SnapSpec | None


class Clock(SystemConfigurator):
    def __init__(self) -> None:
        self.offset_ms = 3

    def check(self) -> bool:
        return True

    def explanation(self) -> str | None:
        return None

    def fix(self) -> None:
        pass


def needs_ip(ip: str) -> str | None:
    return None


# every Blueprint field and every deferred operation, with values JSON can't hold as is
EVERYTHING = autoconnect(
    Viewer.blueprint(),
    Camera.blueprint(mode="video", api_key="s3cret", calibration=Path("front.yaml"))
    .remappings([(Camera, "tf", "camera_tf")])
    .namespace("front", shared={"image"})
    .transports({("front_image", int): LCMTransport.spec("/front/image")})
    .global_config(n_workers=2)
    .requirements(partial(needs_ip, "10.0.0.2"))
    .configurators(Clock())
    .hosted(tags={"gpu": True}, minimum={"gpu_mem": 8})
    .disabled_modules(Viewer),
    ChoiceAtom(
        name="viewer", default="on", choices={"on": Viewer.blueprint(), "off": autoconnect()}
    ),
)
OPERATIONS_CALLED = (
    "disabled_modules",
    "transports",
    "global_config",
    "hosted",
    "remappings",
    "namespace",
    "requirements",
    "configurators",
)
for method, arguments in [
    ("disabled_modules", ((Camera,), {})),
    ("transports", (({("image", int): LCMTransport.spec("/image")},), {})),
    ("global_config", ((), {"robot_ip": "10.0.0.3"})),
    ("hosted", ((), {"host": "nos", "local": False})),
    ("remappings", (([(Viewer, "image", "front_image"), (Viewer, "_snapper", SnapSpec)],), {})),
    ("namespace", (("fleet",), {"shared": ("tf",)})),
    ("requirements", ((needs_ip,), {})),
    ("configurators", ((Clock(),), {})),
]:
    EVERYTHING = getattr(EVERYTHING, method)(*arguments[0], **arguments[1])


def test_the_tree_reads_as_the_code_wrote_it() -> None:
    tree = composition(EVERYTHING, {})
    assert json.loads(json.dumps(tree, allow_nan=False)) == tree
    viewer, camera, choice = tree["autoconnect"]
    assert (viewer["module"], viewer["name"], viewer["kwargs"]) == (
        f"{__name__}.Viewer",
        "viewer",
        {},
    )
    assert viewer["module_refs"] == {"_snapper": {"spec": f"{__name__}.SnapSpec", "optional": True}}
    # Camera.blueprint(...), its class's streams and config, and every call made on it in the order the code makes them
    assert (camera["module"], camera["name"]) == (f"{__name__}.Camera", "camera")
    assert camera["kwargs"]["mode"] == "video"
    assert camera["kwargs"]["calibration"] == {"$type": "pathlib.PosixPath", "value": "front.yaml"}
    assert camera["kwargs"]["api_key"] == constants.HIDDEN
    assert camera["streams"] == {
        "image": {"direction": "out", "type": "int"},
        "tf": {"direction": "out", "type": "str"},
    }
    assert camera["config"]["api_key"]["default"] == constants.HIDDEN
    assert camera["config"]["mode"]["default"] == "photo"
    calls = camera["calls"]
    assert [next(iter(call)) for call in calls] == [
        "remappings",
        "namespace",
        "transports",
        "global_config",
        "disabled_modules",
        "hosted",
        "requirements",
        "configurators",
    ]
    assert calls[0]["remappings"] == [
        {"class": f"{__name__}.Camera", "stream": "tf", "to": "camera_tf"}
    ]
    assert calls[1]["namespace"] == {"prefix": "front", "shared": ["image"]}
    (pinned,) = calls[2]["transports"]
    assert (pinned["stream"], pinned["topic"]) == ("front_image", "/front/image")
    assert pinned["transport"]["args"] == ["/front/image"]
    assert calls[3]["global_config"] == {"n_workers": 2}
    assert calls[4]["disabled_modules"] == [f"{__name__}.Viewer"]
    assert calls[5]["hosted"] == {"tags": {"gpu": True}, "minimum": {"gpu_mem": 8}}
    assert calls[6]["requirements"][0]["$type"] == "functools.partial"
    assert calls[7]["configurators"] == [{"$type": f"{__name__}.Clock", "fields": {"offset_ms": 3}}]
    # a choice is where it's written, its options' subtrees under it
    assert (choice["choice"], choice["default"], list(choice["choices"])) == (
        "viewer",
        "on",
        ["on", "off"],
    )
    assert choice["choices"]["off"] == {"autoconnect": []}
    # the autoconnect's own calls, each as written
    assert [next(iter(call)) for call in tree["calls"]] == list(OPERATIONS_CALLED)
    remappings = tree["calls"][OPERATIONS_CALLED.index("remappings")]["remappings"]
    assert remappings[1] == {
        "class": f"{__name__}.Viewer",
        "stream": "_snapper",
        "to": {"$class": f"{__name__}.SnapSpec"},
    }
    assert tree["calls"][OPERATIONS_CALLED.index("namespace")]["namespace"] == {
        "prefix": "fleet",
        "shared": ["tf"],
    }


def test_a_namespaced_module_shows_its_name_before_the_namespace_and_the_call() -> None:
    tree = composition(
        Camera.blueprint(instance_name="cam").namespace("robot0", shared={"image"}), {}
    )
    assert (tree["name"], tree["kwargs"]) == ("cam", {"instance_name": "cam"})
    assert tree["calls"] == [{"namespace": {"prefix": "robot0", "shared": ["image"]}}]
    unshared_tf = composition(Camera.blueprint().namespace("robot1", share_tf=False), {})
    assert unshared_tf["calls"] == [{"namespace": {"prefix": "robot1", "share_tf": False}}]


def test_the_yaml_writes_a_repeated_part_once_and_reads_back_as_the_tree() -> None:
    twice = autoconnect(
        ChoiceAtom(
            name="mode", default="on", choices={"on": Camera.blueprint(), "off": autoconnect()}
        ),
        Camera.blueprint(mode="video").namespace("front"),
        Camera.blueprint(mode="video").namespace("rear"),
    )
    tree = json.loads(json.dumps(composition(twice, {})))
    text = to_yaml(tree)
    assert yaml.safe_load(text) == tree
    # the second Camera's streams and config are aliases of the first's, named for what they are
    assert text.count("&Camera_streams") == 1 and text.count("*Camera_streams") == 2
    assert text.count("&Camera_config") == 1 and text.count("*Camera_config") == 2
    # an option named on/off stays a string to a YAML 1.1 reader
    assert "'on':" in text and "'off':" in text


def test_the_blueprint_answer_carries_its_composition_as_yaml_or_json(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    tree = json.loads(json.dumps(composition(EVERYTHING, {})))

    async def introspected(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        return {
            "name": "everything",
            "file": None,
            "line": None,
            "modules": [],
            "composition": tree,
        }

    state.listed = [{"name": "everything", "kind": "builtin"}]
    monkeypatch.setattr(state, "introspected", introspected)
    shown = client.get("/catalog/blueprints/everything").json()
    assert "composition" not in shown and "choices" not in shown
    assert yaml.safe_load(shown["composition_yaml"]) == tree
    plain = client.get("/catalog/blueprints/everything?format=json").json()
    assert plain["composition"] == tree and "composition_yaml" not in plain


def test_a_value_json_cant_hold_is_tagged_with_its_type_and_data() -> None:
    from dimos.msgs.geometry_msgs.Vector3 import Vector3

    assert tagged(Vector3(1.0, 2.0, 3.0)) == {
        "$type": "dimos.msgs.geometry_msgs.Vector3.Vector3",
        "fields": {"x": 1.0, "y": 2.0, "z": 3.0},
    }
    assert tagged({"token": "abc", "inner": {"password": "x", "ok": 1}}) == {
        "token": constants.HIDDEN,
        "inner": {"password": constants.HIDDEN, "ok": 1},
    }
    assert tagged(float("nan")) == {"$type": "float", "repr": "nan"}
    shade = enum.Enum("Shade", {"DARK": "dark"})
    assert tagged(shade.DARK) == {"$type": f"{__name__}.Shade", "value": "dark"}
    assert tagged(needs_ip) == {"$function": f"{__name__}.needs_ip"}


def test_a_value_inside_itself_is_shown_once_then_by_its_repr() -> None:
    looped: list[Any] = [1]
    looped.append(looped)
    assert tagged(looped) == [1, {"$type": "list", "repr": "[1, [...]]"}]


def test_a_node_call_field_or_value_it_doesnt_know_raises_instead_of_passing_through() -> None:
    class Opaque:
        __slots__ = ()

    with pytest.raises(UnsupportedError, match="Opaque"):
        composition(Camera.blueprint(mode=Opaque()), {})

    def teleport(blueprint: Any) -> Any:
        return blueprint

    unknown_call = dataclasses.replace(EVERYTHING._operations[0], method=teleport)
    with pytest.raises(UnsupportedError, match="teleport"):
        composition(dataclasses.replace(EVERYTHING, _operations=(unknown_call,)), {})

    @dataclasses.dataclass(frozen=True)
    class NewKind:
        blueprints: tuple[Any, ...] = ()

    with pytest.raises(UnsupportedError, match="NewKind"):
        composition(autoconnect(NewKind()), {})  # type: ignore[arg-type]

    @dataclasses.dataclass(frozen=True)
    class Grown(blueprints.Blueprint):
        priority: int = 0

    grown = Grown(blueprints=Camera.blueprint().blueprints)
    with pytest.raises(UnsupportedError, match="priority"):
        composition(grown, {})


def test_every_registered_blueprint_serializes() -> None:
    """A blueprint that imports serializes; only a missing optional dependency (the scan records it) is skipped."""
    from dimos.robot.all_blueprints import all_blueprints
    from dimos.robot.get_all_blueprints import get_by_name

    failed = {}
    for name in sorted(all_blueprints):
        try:
            blueprint = get_by_name(name)
        except ImportError:
            continue
        try:
            # as built, before any JSON round trip: YAML's safe writer refuses anything but plain JSON types
            tree = composition(blueprint)
            json.dumps(tree, allow_nan=False)
            to_yaml(tree)
        except Exception as error:
            failed[name] = f"{type(error).__name__}: {error}"
    assert not failed
