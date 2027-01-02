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

"""Build a pose-only scene of visible surfaces for camera and LiDAR queries."""

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.models.mujoco import read_spec
from dimos.sim2.scene import is_spawn_point
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def build_sensor_scene(scene: UsdModel) -> mujoco.MjSpec:
    root = str(scene.source_path.parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "sensor geometry", root or None))
    # Removing joints makes the importer produce independent bodies. Keep
    # the exact geometry and body IDs; observations provide their poses.
    instances = []
    remove = []
    for prim in stage.Traverse(pxr.Usd.TraverseInstanceProxies()):
        if prim.IsInstance():
            instances.append(prim.GetPath())
        if prim.IsA(pxr.UsdPhysics.Joint) or str(prim.GetTypeName()).startswith(
            ("MjcActuator", "MjcSensor", "MjcTendon", "MjcKeyframe")
        ):
            remove.append(prim.GetPath())
        elif prim.IsA(pxr.UsdGeom.Gprim):
            if pxr.UsdGeom.Imageable(
                prim
            ).ComputePurpose() == pxr.UsdGeom.Tokens.guide and is_spawn_point(prim.GetParent()):
                remove.append(prim.GetPath())
                continue
            group = prim.GetAttribute("mjc:group").Get()
            if pxr.UsdGeom.Imageable(prim).ComputeVisibility() == pxr.UsdGeom.Tokens.invisible or (
                group is not None and group >= 3
            ):
                # Query scenes contain optical surfaces. Hidden collision
                # hulls remain in physics, but need no render/raycast resources.
                remove.append(prim.GetPath())
    # Deactivation also hides geometry contributed by referenced layers;
    # deleting only the local spec would expose that weaker geometry again.
    with pxr.Sdf.ChangeBlock():
        # Only the sensor copy needs editable descendants to strip joints and guides.
        for path in instances:
            pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).instanceable = False
        for path in remove:
            pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).active = False
    usd = str(stage.GetRootLayer().ExportToString())
    spec = read_spec(usd, named_sites=True)
    for kind in (
        "actuators",
        "sensors",
        "tendons",
        "equalities",
        "excludes",
        "pairs",
        "keys",
        "joints",
    ):
        for element in list(getattr(spec, kind)):
            spec.delete(element)
    for body in list(spec.bodies)[1:]:
        body.mocap = True
    return spec
