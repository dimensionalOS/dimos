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


"""Load the composed USD directly with MuJoCo's native USD importer."""

from collections import Counter
from importlib import import_module
from importlib.util import find_spec
from pathlib import Path
import sys
from typing import Any

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import STANDARD_GRAVITY
from dimos.sim2.description import materialize_scene
from dimos.sim2.mujoco.names import follow, tendon_paths
from dimos.sim2.scene import is_spawn_point
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import named_frame_paths, world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr, open_stage


def register_usd_reader() -> None:
    """Load the optional native importer before asking MuJoCo to read a USD layer."""
    # On Linux, MuJoCo's USD plugin crashes a Drake parser loaded after it, so load Drake first.
    if sys.platform == "linux" and find_spec("pydrake") is not None:
        import_module("pydrake.multibody.parsing")
    try:
        import_module("mujoco._usd")
    except ImportError as exc:
        raise ImportError(
            "MuJoCo's USD importer requires dimos-simulation[sim2] on Python 3.11-3.13 "
            "(uv sync --package dimos-simulation --python 3.12 --extra sim2)."
        ) from exc


def build_scene(
    scene: UsdModel,
    dt_ns: int | None = None,
    *,
    kinematic: bool = False,
    gravity_world: tuple[float, float, float] = STANDARD_GRAVITY,
) -> mujoco.MjSpec:
    """The scene's MjSpec, stepping every ``dt_ns`` (default: the scene's own timestep)."""
    if dt_ns is not None and dt_ns <= 0:
        raise ValueError("dt must be positive")
    register_usd_reader()
    # Absolute, so the cached copy still finds assets next to a scene opened by a relative path.
    root = str(scene.source_path.absolute().parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    if kinematic:
        pxr = load_pxr()
        visible_groups = {
            group for group, shown in enumerate(mujoco.MjvOption().geomgroup) if shown
        }
        stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "sensor geometry", root or None))
        # Without joints every body is independent; observations give their poses.
        remove = []
        for prim in list(stage.Traverse()):
            if not prim:
                continue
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
                # Hidden collision hulls (invisible, or in a group MuJoCo's viewer hides) need no render or raycast.
                if pxr.UsdGeom.Imageable(
                    prim
                ).ComputeVisibility() == pxr.UsdGeom.Tokens.invisible or (
                    group is not None and group not in visible_groups
                ):
                    remove.append(prim.GetPath())
        # Deactivate, not delete: deleting the local spec would expose a referenced layer's geometry again.
        with pxr.Sdf.ChangeBlock():
            for path in remove:
                pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).active = False
        usd = str(stage.GetRootLayer().ExportToString())
    local = materialize_scene(UsdModel.from_layer(usd))
    spec = mujoco.MjSpec.from_file(str(local.source_path))
    apply_sliding_friction(spec, load_pxr().Usd.Stage.Open(str(local.source_path)))
    if kinematic:
        add_named_sites(spec, Path(str(local.source_path)))
    _bind_names(spec, local)
    if dt_ns is not None:
        spec.option.timestep = dt_ns / 1e9
    spec.option.gravity = gravity_world
    spec.compiler.fusestatic = False
    if not kinematic:
        return spec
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


def apply_sliding_friction(spec: mujoco.MjSpec, stage: Any) -> None:
    """Give each geom (named by its prim path) the friction of its collider's, or nearest ancestor's, bound physics material, which MuJoCo's USD reader drops."""
    geoms = {geom.name: geom for geom in spec.geoms}
    bound: dict[str, float | None] = {}
    # The composed stage, so bindings and materials from sublayers and references count too.
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        friction = bound.get(str(prim.GetParent().GetPath()))
        binding = prim.GetRelationship("material:binding:physics")
        targets = binding.GetTargets() if binding else []
        if targets:
            material = stage.GetPrimAtPath(targets[0])
            attribute = material.GetAttribute("physics:dynamicFriction") if material else None
            friction = float(attribute.Get()) if attribute and attribute.HasValue() else None
        bound[path] = friction
        geom = geoms.get(path)
        if geom is not None and friction is not None:
            geom.friction = (friction, geom.friction[1], geom.friction[2])


def add_named_sites(spec: mujoco.MjSpec, layer: Path) -> None:
    """A site for each prim the world names as a tf frame (a mount, a sensor's frame) that MuJoCo made no body of, on the body it rides."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    # MuJoCo names a body and a site by its prim path.
    bodies = {body.name: body for body in spec.bodies}
    taken = {*bodies, *(site.name for site in spec.sites)}
    cache = pxr.UsdGeom.XformCache()
    named = {path for top in stage.Traverse() for path in named_frame_paths(top)}
    for path in sorted(named, key=str):
        prim = stage.GetPrimAtPath(path)
        if str(path) in taken or not prim or not prim.IsA(pxr.UsdGeom.Xformable):
            continue
        holder = prim.GetParent()
        while holder and not holder.IsPseudoRoot() and str(holder.GetPath()) not in bodies:
            holder = holder.GetParent()
        if holder and not holder.IsPseudoRoot():
            body, (offset, _) = (
                bodies[str(holder.GetPath())],
                cache.ComputeRelativeTransform(prim, holder),
            )
        else:
            body, offset = spec.worldbody, cache.GetLocalToWorldTransform(prim)
        placed = pxr.Gf.Transform(offset)
        quat = placed.GetRotation().GetQuat()
        body.add_site(
            name=str(path),
            rgba=(0, 0, 0, 0),
            pos=list(placed.GetTranslation()),
            quat=[quat.GetReal(), *quat.GetImaginary()],
        )


def _bind_names(spec: mujoco.MjSpec, scene: UsdModel) -> None:
    """Bind native paths to the same mounted frame IDs as HardwareModule."""
    prims = world_frame_prims(open_stage(scene.usd, root=scene.asset_root))
    frames = {path: name for name, path in prims.items()}
    wraps = tendon_paths(spec)
    names = {}
    for kind in ("bodies", "joints", "sites", "cameras"):
        used: set[str] = set()
        for element in getattr(spec, kind):
            old = element.name
            if not old:
                continue
            path = old.lstrip("/")
            name = frames.get(path, path)
            if name in used:
                raise ValueError(f"duplicate USD {kind} ID: {name}")
            used.add(name)
            names[old] = name
            element.name = name
    follow(spec, names, wraps)
    # An actuator takes its target's name when it is the only one driving it.
    targets = Counter(actuator.target for actuator in spec.actuators)
    taken = {actuator.name for actuator in spec.actuators}
    actuators = {}
    for actuator in spec.actuators:
        if targets[actuator.target] == 1 and actuator.target not in taken:
            taken.discard(actuator.name)
            taken.add(actuator.target)
            actuators[actuator.name] = actuator.target
            actuator.name = actuator.target
    follow(spec, actuators)
