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
from functools import partial
import json
from pathlib import Path
from typing import Any, Protocol

from dimos.core.coordination import blueprints
from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out, TransportSpec
from dimos.core.transport import LCMTransport
from dimos.protocol.service.system_configurator.base import SystemConfigurator
from dimos.spec.utils import Spec
from experimental.gateway import constants
from experimental.gateway.composition import FIELDS, NOT_SERIALIZED, OPERATIONS, composition, tagged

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
    .namespace("front", shared={"image"})
    .remappings([("front/camera", "image", "front_image")])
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


def keys(found: dict[str, Any], json_key: str) -> bool:
    head, _, rest = json_key.partition(".")
    return head in found and (not rest or keys(found[head], rest))


def test_everything_a_blueprint_stores_is_in_its_composition() -> None:
    served = composition(EVERYTHING, {})
    assert json.loads(json.dumps(served, allow_nan=False)) == served
    leaf = served["parts"][1]
    assert all(keys(leaf, key) for key in FIELDS["Blueprint"].values())
    camera = leaf["modules"][0]
    assert all(keys(camera, key) for key in FIELDS["BlueprintAtom"].values())
    assert camera["name"] == "front/camera"
    assert camera["kwargs"]["mode"] == "video"
    assert camera["kwargs"]["calibration"] == {"$type": "pathlib.PosixPath", "value": "front.yaml"}
    # secrets stay on the robot, whether set or defaulted
    assert camera["kwargs"]["api_key"] == constants.HIDDEN
    assert camera["config"]["api_key"]["default"] == constants.HIDDEN
    assert camera["config"]["mode"]["default"] == "photo"
    assert camera["streams"] == [{"name": "image", "type": "int", "direction": "out"}]
    viewer = served["parts"][0]["modules"][0]
    assert viewer["module_refs"] == [
        {"name": "_snapper", "spec": f"{__name__}.SnapSpec", "optional": True}
    ]
    # a namespace applied to a concrete fragment shows as its result: prefixed names, remapped streams
    assert {"instance": "front/camera", "stream": "image", "to": "front_image"} in leaf[
        "remappings"
    ]
    (pinned,) = leaf["transports"]
    assert (pinned["name"], pinned["topic"], pinned["raw"]) == (
        "front_image",
        "/front/image",
        "/front/image",
    )
    assert pinned["transport"]["args"] == ["/front/image"]
    assert leaf["global_config"] == {"n_workers": 2}
    assert leaf["requirements"][0]["$type"] == "functools.partial"
    assert leaf["configurators"] == [{"$type": f"{__name__}.Clock", "fields": {"offset_ms": 3}}]
    assert leaf["hosted"][0]["tags"] == {"gpu": True}
    assert leaf["disabled_modules"] == [f"{__name__}.Viewer"]
    # deferred operations stay unapplied, in order, each with all its arguments
    operations = served["operations"]
    assert [operation["op"] for operation in operations] == list(OPERATIONS)
    for operation in operations:
        assert set(operation) == {"op", *OPERATIONS[operation["op"]]}
    remappings = next(op for op in operations if op["op"] == "remappings")["entries"]
    assert remappings[1] == {
        "module": {"class": f"{__name__}.Viewer", "name": "viewer"},
        "stream": "_snapper",
        "to": {"$class": f"{__name__}.SnapSpec"},
    }
    choice = served["parts"][2]
    assert (choice["id"], choice["default"], [o["value"] for o in choice["options"]]) == (
        "viewer",
        "on",
        ["on", "off"],
    )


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
    assert tagged(needs_ip) == {"$function": f"{__name__}.needs_ip"}


def test_a_value_inside_itself_is_shown_once_then_by_its_repr() -> None:
    looped: list[Any] = [1]
    looped.append(looped)
    assert tagged(looped) == [1, {"$type": "list", "repr": "[1, [...]]"}]
