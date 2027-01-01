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


from collections.abc import Iterable
from pathlib import Path
from typing import Any

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.sim2.models.mujoco import add_named_sites, bind_names, register_usd_reader
from dimos.sim2.physics.backend.mujoco.drives import usd_with_mjc_servos
from dimos.sim2.physics.backend.mujoco.names import resolved, shorten
from dimos.sim2.scene import layer_file, spawn_volume_paths, usd_layer
from dimos.sim2.utils.devices import SimulatedRobot, validate
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import load_pxr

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


def _apply_sliding_friction(spec: mujoco.MjSpec, layer: Path) -> int:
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


def _drop_spawn_volumes(spec: mujoco.MjSpec, layer: Path) -> None:
    """Leave out the spawn points' volumes: guides for what fits a spot, which neither collide nor render."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return

    volumes = spawn_volume_paths(layer)
    for geom in [geom for geom in spec.geoms if geom.name in volumes]:
        spec.delete(geom)


def build_scene(
    scene: UsdModel,
    dt_ns: int | None = 2_000_000,
    *,
    gravity_world: tuple[float, float, float] = (0, 0, -9.81),
    simulated: Iterable[SimulatedRobot] = (),
    body_frames: dict[str, str] | None = None,
) -> mujoco.MjSpec:
    """Compile the same USD for live and offline use. None keeps the authored timestep."""
    if dt_ns is not None and not 0 < dt_ns <= 20_000_000:
        raise ValueError("dt must be in (0, .02] seconds")
    # Local files can name Git LFS pointers. Composed layers already have resolved assets.
    layer = (
        usd_layer(scene, transform=usd_with_mjc_servos)
        if scene.source_path is not None
        else layer_file(usd_with_mjc_servos(scene.usd), "scene")
    )
    spec = compile_world(layer, simulated, body_frames=body_frames)
    if dt_ns is not None:
        spec.option.timestep = dt_ns / 1e9
    spec.option.gravity = gravity_world
    return spec


def compile_world(
    scene: Path,
    simulated: Iterable[SimulatedRobot] = (),
    ids: Iterable[str] | None = None,
    *,
    body_frames: dict[str, str] | None = None,
) -> mujoco.MjSpec:
    """The world's MjSpec: what physics needs, so no lights or looks (a view adds those)."""
    if Path(scene).suffix.lower() in USD_SUFFIXES:
        register_usd_reader()
    robots = list(simulated)
    validate(robots)
    owners = [robot.robot_id for robot in robots] if ids is None else list(ids)

    world = mujoco.MjSpec.from_file(str(scene))
    _apply_sliding_friction(world, Path(scene))
    _drop_spawn_volumes(world, Path(scene))
    placements: dict[str, str] = {}
    frames: dict[str, str] = {}
    if scene.suffix.lower() in USD_SUFFIXES:
        add_named_sites(world, Path(scene))
        pxr = load_pxr()
        stage = pxr.Usd.Stage.Open(str(scene))
        world.compiler.fusestatic = False
        if not any(
            prim.GetAttribute("mjc:option:integrator").HasAuthoredValue()
            for prim in stage.Traverse()
            if prim.IsA(pxr.UsdPhysics.Scene)
        ):
            world.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        frames = world_frame_prims(stage)
        if not owners and not robots:
            # An unmounted scene uses the same USD paths in a stepped run as in SimModule.
            bind_names(world, frames)
            return world
        placements = {owner: frames[owner] for owner in owners if owner in frames}
    renames = shorten(world, ids=owners, placements=placements)
    if body_frames is not None and frames:
        # Keep native short names internal. Every sensor sees the frame IDs
        # of the composed hardware USD, including aliases such as base_link.
        paths = {new: old for old, new in renames.items()}
        names = {path.lstrip("/"): name for name, path in frames.items()}
        for link in list(world.bodies)[1:]:
            path = paths.get(link.name, link.name).lstrip("/")
            body_frames[link.name] = names.get(path, path)
    for robot in robots:
        standing = resolved(
            [body.name for body in world.bodies], f"{robot.robot_id}/{robot.model.root_link}"
        )
        if standing is None:
            raise ValueError(
                f"{robot.robot_id}: no body {robot.model.root_link!r} in the world; a robot is in the "
                f"world by being mounted, so mount it onto a frame of the scene"
            )
    for key in list(world.keys) if robots else ():
        world.delete(key)
    fixed = {robot.robot_id for robot in robots if not robot.free}
    for robot_id in owners:
        if robot_id not in fixed:
            _free_if_unjointed(world, robot_id)
    return world


def _free_if_unjointed(spec: mujoco.MjSpec, robot_id: str) -> None:
    prefix = f"{robot_id}/"
    for body in list(spec.bodies):
        name = body.name or ""
        parent = body.parent
        if not name.startswith(prefix) or (parent.name or "").startswith(prefix):
            continue
        holder = body
        while holder.parent is not None and (holder.parent.name or "") != "world":
            holder = holder.parent
        if not any(part.joints for part in _chain(body, holder)):
            holder.add_freejoint()


def _chain(body: Any, holder: Any) -> list[Any]:
    parts = [body]
    while parts[-1] is not holder and parts[-1].parent is not None:
        parts.append(parts[-1].parent)
    return parts
