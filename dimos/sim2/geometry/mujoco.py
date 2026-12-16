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

from importlib import import_module
from pathlib import Path
from typing import Any

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import materialize_scene
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.frames import named_frame_paths, world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr, open_stage

USD_SUFFIXES = frozenset({".usd", ".usda", ".usdc", ".usdz"})


def _sliding_friction(layer: Path) -> dict[str, float]:
    """Sliding friction per prim path from each collider's (or its nearest ancestor's) bound physics material, which MuJoCo's USD reader drops."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return {}

    pxr = load_pxr()
    opened = pxr.Sdf.Layer.FindOrOpen(str(layer))
    if opened is None:
        return {}
    materials: dict[str, float] = {}
    bound: dict[str, str] = {}
    stack: list[tuple[Any, str | None]] = [(opened.pseudoRoot, None)]
    while stack:
        spec, inherited = stack.pop()
        attribute = spec.properties.get("physics:dynamicFriction") if spec.properties else None
        if attribute is not None and attribute.default is not None:
            materials[str(spec.path)] = float(attribute.default)
        binding = spec.relationships.get("material:binding:physics") if spec.relationships else None
        targets = binding.targetPathList.explicitItems if binding is not None else []
        here = str(targets[0]) if targets else inherited
        if here is not None:
            bound[str(spec.path)] = here
        stack.extend((child, here) for child in spec.nameChildren)
    return {path: materials[material] for path, material in bound.items() if material in materials}


def apply_sliding_friction(spec: mujoco.MjSpec, layer: Path) -> int:
    """Give every geom the friction its layer declares. A geom MuJoCo named by prim path."""
    friction = _sliding_friction(layer)
    if not friction:
        return 0
    applied = 0
    for geom in spec.geoms:
        wanted = friction.get(geom.name)
        if wanted is None or wanted == geom.friction[0]:
            continue
        geom.friction = (wanted, geom.friction[1], geom.friction[2])
        applied += 1
    return applied


def build_scene(
    scene: UsdModel,
    dt_ns: int = 2_000_000,
    *,
    kinematic: bool = False,
    gravity_world: tuple[float, float, float] = (0, 0, -9.81),
) -> mujoco.MjSpec:
    if not 0 < dt_ns <= 20_000_000:
        raise ValueError("dt must be in (0, .02] seconds")
    try:
        import_module("mujoco._usd")
    except ImportError as exc:
        raise ImportError(
            "Sim2 requires MuJoCo's USD importer: install dimos[sim] on Python 3.11-3.13 (use uv sync --python 3.12 --extra sim)"
        ) from exc
    root = str(scene.source_path.parent) if scene.source_path else ""
    usd = resolve_usd_assets(scene.usd, root)
    if kinematic:
        pxr = load_pxr()
        stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "sensor geometry", root or None))
        # Removing joints makes the importer produce independent bodies. Keep
        # the exact geometry and body IDs; observations provide their poses.
        remove = []
        for prim in list(stage.Traverse()):
            if not prim:
                continue
            if prim.IsA(pxr.UsdPhysics.Joint) or str(prim.GetTypeName()).startswith(
                ("MjcActuator", "MjcSensor", "MjcTendon", "MjcKeyframe")
            ):
                remove.append(prim.GetPath())
            elif prim.IsA(pxr.UsdGeom.Gprim):
                group = prim.GetAttribute("mjc:group").Get()
                imageable = pxr.UsdGeom.Imageable(prim)
                if (
                    imageable.ComputeVisibility() == pxr.UsdGeom.Tokens.invisible
                    or imageable.ComputePurpose() == pxr.UsdGeom.Tokens.guide
                    or (group is not None and group >= 3)
                ):
                    # Spawn volumes and other guides can be inherited through
                    # references. They must never occlude cameras or lidar.
                    remove.append(prim.GetPath())
        # Deactivation also hides geometry contributed by referenced layers;
        # deleting only the local spec would expose that weaker geometry again.
        with pxr.Sdf.ChangeBlock():
            for path in remove:
                pxr.Sdf.CreatePrimInLayer(stage.GetRootLayer(), path).active = False
        usd = str(stage.GetRootLayer().ExportToString())
    local = materialize_scene(UsdModel.from_layer(usd))
    spec = mujoco.MjSpec.from_file(str(local.source_path))
    if kinematic:
        add_named_sites(spec, Path(str(local.source_path)))
    else:
        apply_sliding_friction(spec, Path(str(local.source_path)))
    _bind_names(spec, local)
    spec.option.timestep = dt_ns / 1e9
    spec.option.gravity = gravity_world
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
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
            size=(0.001, 0.001, 0.001),
            rgba=(0, 0, 0, 0),
            pos=list(placed.GetTranslation()),
            quat=[quat.GetReal(), *quat.GetImaginary()],
        )


def _bind_names(spec: mujoco.MjSpec, scene: UsdModel) -> None:
    """Bind native paths to the same mounted frame IDs as HardwareModule."""
    prims = world_frame_prims(open_stage(scene.usd, root=scene.asset_root))
    frames = {path: name for name, path in prims.items()}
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
    # Follow references when replacing importer-generated paths, as in Jeff's loader.
    for kind, fields in {
        "actuators": ("target", "refsite", "slidersite"),
        "sensors": ("objname", "refname"),
        "equalities": ("name1", "name2"),
        "excludes": ("bodyname1", "bodyname2"),
    }.items():
        for element in getattr(spec, kind):
            for field in fields:
                value = getattr(element, field)
                if value in names:
                    setattr(element, field, names[value])
    for actuator in spec.actuators:
        actuator.name = actuator.target


def compile_scene(
    scene: UsdModel,
    dt_ns: int = 2_000_000,
    *,
    gravity_world: tuple[float, float, float] = (0, 0, -9.81),
) -> mujoco.MjModel:
    return build_scene(scene, dt_ns, gravity_world=gravity_world).compile()
