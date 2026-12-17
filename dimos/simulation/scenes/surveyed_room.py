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


"""A pinned survey as ordinary Sim2 hardware. No capture or fitting packages at runtime."""

from dataclasses import replace
import hashlib
import json
from pathlib import Path
from typing import Any, Literal

from pydantic import model_validator

from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.scene import SimScene, SimSceneConfig, scene_usd, skeleton_scene
from dimos.utils.usd_utils.pxr import layer_from, load_pxr
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

# Same numerical contact model as Sim2's logistics room. It reduces
# static friction creep under a sustained pinch. No material changes.
_LOGISTICS_CONTACTS = """
def PhysicsScene "PhysicsScene" (
    apiSchemas = ["MjcSceneAPI"]
)
{
    uniform token mjc:option:cone = "elliptic"
    uniform double mjc:option:impratio = 10
}
"""


def _logistics_contacts(usd: UsdModel) -> UsdModel:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "survey", usd.asset_root))
    if any(prim.IsA(pxr.UsdPhysics.Scene) for prim in stage.Traverse()):
        return usd
    return replace(usd, _text=usd.usd + _LOGISTICS_CONTACTS)


class SurveyedRoomConfig(SimSceneConfig):
    """Support a pinned scene in a launch file as well as a pre-validated USD model."""

    contact_profile: Literal["authored", "logistics"] = "authored"
    scene_file: Path | None = None
    scene_sha256: str | None = None

    @model_validator(mode="before")
    @classmethod
    def _reviewed_scene(cls, values: Any) -> Any:
        if not isinstance(values, dict):
            return values
        path, revision = values.get("scene_file"), values.get("scene_sha256")
        if path is not None or revision is not None:
            if not path or not revision:
                raise ValueError("Select both the scene file and its reviewed revision")
            values = {**values, "usd": reviewed_usd(Path(path), revision)}
        if values.get("contact_profile") == "logistics" and "usd" in values:
            values = {**values, "usd": _logistics_contacts(values["usd"])}
        return values


class SurveyedRoom(SimScene):
    """Mount hardware at the reviewed start of a phone-derived workspace."""

    config: SurveyedRoomConfig
    mounts = Mounts(main="world/spawn")


def load_room(output: Path, revision: str) -> SimSceneConfig:
    """Check all runtime inputs against the revision selected before a trial."""
    raw = (output / "report.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != revision:
        raise ValueError("Different room revision")
    report = json.loads(raw)
    for name in ("room.json", "scene.usda", "occupancy.lcm"):
        if hashlib.sha256((output / name).read_bytes()).hexdigest() != report["sha256"][name]:
            raise ValueError(f"Changed {name}. Re-export and validate the reviewed scene")
    return SimSceneConfig(usd=scene_usd(output / "scene.usda"))


def reviewed_usd(path: Path, revision: str) -> UsdModel:
    """Check a reviewed visual revision before moving meshes to Sim2 sidecars.

    This binds the full scene and texture bytes. The survey report and map
    still require load_room when evaluating a route.
    """
    scene = scene_usd(path.resolve())
    if scene_revision(scene.with_hashes()) != revision:
        raise ValueError("The reviewed USD or a referenced asset changed")
    result = skeleton_scene(scene)
    problems = usd_skeleton_problems(result)
    if problems:
        raise ValueError("\n".join(problems))
    return result
