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

"""The geometry-only MuJoCo scene that cameras and ray casts look at: every body is posed from observations."""

from pathlib import Path
from typing import Any

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import materialize_scene
from dimos.sim2.geometry.mujoco import add_named_sites, bind_names, register_usd_reader
from dimos.sim2.heightfield import add_heightfields
from dimos.sim2.scene import is_spawn_point
from dimos.simulation.sim_world.body import SCENE_VISUAL_GROUP
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# What only dynamics needs; a posed scene has no use for it.
_DYNAMICS = ("actuators", "sensors", "tendons", "equalities", "excludes", "pairs", "keys", "joints")


def build_optical_scene(scene: UsdModel, *, cast_group: int = SCENE_VISUAL_GROUP) -> mujoco.MjSpec:
    """``cast_group``'s geometry and named frames, each body a mocap body to be posed from observations: the scene's visible surfaces by default, or (e.g. COLLISION_GROUP) its colliders, for a raycaster that casts against those instead."""
    register_usd_reader()
    root = str(scene.source_path.absolute().parent) if scene.source_path else ""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(
        layer_from(pxr, resolve_usd_assets(scene.usd, root), "sensor geometry", root or None)
    )
    shown = mujoco.MjvOption().geomgroup
    if cast_group == SCENE_VISUAL_GROUP:
        visible_groups = {group for group, visible in enumerate(shown) if visible}
    else:
        visible_groups = {cast_group}
    hidden_group = next(group for group in range(len(shown)) if group not in visible_groups)
    # Prim paths to deactivate, and rigid-body hulls to keep but hide.
    remove: list[Any] = []
    hide: list[Any] = []
    for prim in list(stage.Traverse()):
        if not prim:
            continue
        if prim.IsA(pxr.UsdPhysics.Joint) or str(prim.GetTypeName()).startswith(
            ("MjcActuator", "MjcSensor", "MjcTendon", "MjcKeyframe")
        ):
            remove.append(prim.GetPath())
        elif prim.IsA(pxr.UsdGeom.Gprim):
            imageable = pxr.UsdGeom.Imageable(prim)
            if imageable.ComputePurpose() == pxr.UsdGeom.Tokens.guide and is_spawn_point(
                prim.GetParent()
            ):
                remove.append(prim.GetPath())
                continue
            group = prim.GetAttribute("mjc:group").Get()
            # An untagged geom is MuJoCo's default group 0. Outside cast_group (invisible too, for the visible case): no render or raycast.
            effective_group = SCENE_VISUAL_GROUP if group is None else group
            if (
                imageable.ComputeVisibility() == pxr.UsdGeom.Tokens.invisible
                or effective_group not in visible_groups
            ):
                # A hull that is itself a rigid body stays, hidden, since physics still sends its pose.
                rigid = prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
                (hide if rigid else remove).append(prim.GetPath())
    # Deactivate, not delete: deleting the local spec would expose a referenced layer's geometry again.
    with pxr.Sdf.ChangeBlock():
        for path in remove:
            pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).active = False
    for path in hide:
        prim = stage.GetPrimAtPath(path)
        pxr.UsdGeom.Imageable(prim).MakeVisible()
        prim.AddAppliedSchema("MjcCollisionAPI")
        prim.GetAttribute("mjc:group").Set(hidden_group)
    local = materialize_scene(UsdModel.from_layer(str(stage.GetRootLayer().ExportToString())))
    spec = mujoco.MjSpec.from_file(str(local.source_path))
    # MuJoCo's USD reader leaves out heightfield ground (ColliderPolicy's, always COLLISION_GROUP), as compile_world adds it too.
    add_heightfields(spec, stage)
    add_named_sites(spec, Path(str(local.source_path)))
    bind_names(spec, local)
    spec.compiler.fusestatic = False
    for kind in _DYNAMICS:
        for element in list(getattr(spec, kind)):
            spec.delete(element)
    for body in list(spec.bodies)[1:]:
        body.mocap = True
    return spec
