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


from collections.abc import Iterable
from pathlib import Path
from typing import Any

import mujoco

from dimos.packages.sim2.protocols.names import resolved, shorten
from dimos.packages.sim2.protocols.sim import PEOPLE_BIT, SimulatedRobot, validate

USD_SUFFIXES = frozenset({".usd", ".usda", ".usdc", ".usdz"})


def spec_bodies(spec: mujoco.MjSpec) -> list[Any]:
    """spec.bodies (the world first, then depth first) in one walk: spec.bodies finds each next body from the top of the tree, quadratic in a big scene."""
    bodies: list[Any] = []
    stack = [spec.worldbody]
    while stack:
        body = stack.pop()
        bodies.append(body)
        stack.extend(reversed(body.bodies))
    return bodies


def spec_geoms(spec: mujoco.MjSpec) -> list[Any]:
    """spec.geoms (each body's own, bodies depth first), with no walk from the top per geom; MuJoCo still finds each next geom of a body from its first, so a build walks them once and passes the list on."""
    return [geom for body in spec_bodies(spec) for geom in body.geoms]


def _register_usd_reader(scene: Path) -> None:
    if scene.suffix.lower() not in USD_SUFFIXES:
        return
    try:
        import mujoco._usd  # noqa: F401
    except ImportError as error:
        raise ImportError(
            f"{scene} is a USD layer and this MuJoCo cannot read one: {error}"
        ) from error


def _sliding_friction(layer: Path) -> dict[str, float]:
    """Sliding friction per prim path from each collider's (or its nearest ancestor's) bound physics material, which MuJoCo's USD reader drops."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return {}
    from dimos.utils.usd_utils.pxr import load_pxr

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


def _apply_sliding_friction(geoms: list[Any], layer: Path) -> None:
    """Give every geom the friction its layer declares. A geom MuJoCo named by prim path."""
    friction = _sliding_friction(layer)
    for geom in geoms:
        wanted = friction.get(geom.name)
        if wanted is None or wanted == geom.friction[0]:
            continue
        geom.friction = (wanted, geom.friction[1], geom.friction[2])


def _contact_bits(layer: Path) -> dict[str, tuple[int, int]]:
    """(contype, conaffinity) per collider prim path that declares them (mjc:contype, mjc:conaffinity), which MuJoCo's USD reader drops."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return {}
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    bits: dict[str, tuple[int, int]] = {}
    for prim in stage.Traverse():
        contype, conaffinity = (
            prim.GetAttribute("mjc:contype"),
            prim.GetAttribute("mjc:conaffinity"),
        )
        if contype.HasAuthoredValue() or conaffinity.HasAuthoredValue():
            bits[str(prim.GetPath())] = (
                int(contype.Get()) if contype.HasAuthoredValue() else 1,
                int(conaffinity.Get()) if conaffinity.HasAuthoredValue() else 1,
            )
    return bits


def _apply_contact_bits(geoms: list[Any], layer: Path) -> None:
    """Give every geom the contact bits its layer declares (0 and 0: one that touches nothing, which rays and cameras still see). A geom MuJoCo named by prim path."""
    bits = _contact_bits(layer)
    if not bits:
        return
    for geom in geoms:
        wanted = bits.get(geom.name)
        if wanted is not None:
            geom.contype, geom.conaffinity = wanted


def _drop_spawn_volumes(spec: mujoco.MjSpec, geoms: list[Any], layer: Path) -> list[Any]:
    """Leave out the spawn points' volumes: guides for what fits a spot, which neither collide nor render; the geoms left."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return geoms
    from dimos.packages.sim2.protocols.scene import spawn_volume_paths

    volumes = spawn_volume_paths(layer)
    # Gathered into one frame per body and deleted a frame at a time: each spec.delete copies the whole model.
    frames: dict[str, Any] = {}
    for geom in [geom for geom in geoms if geom.name in volumes]:
        body = geom.parent
        if body.name not in frames:
            frames[body.name] = body.add_frame()
        geom.set_frame(frames[body.name])
    for frame in frames.values():
        spec.delete(frame)
    return [geom for geom in geoms if geom.name not in volumes]


def _add_named_sites(spec: mujoco.MjSpec, layer: Path) -> None:
    """A site for each tf frame the world names on a prim (a mount, a sensor's frame) that MuJoCo made no body of, on the body it rides, named by its tf id, as a sensor asks for it."""
    if layer.suffix.lower() not in USD_SUFFIXES:
        return
    from dimos.utils.usd_utils.frames import named_frame_paths, world_frame_prims
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(layer))
    # MuJoCo names a body and a site by its prim path.
    every = spec_bodies(spec)
    bodies = {body.name: body for body in every}
    taken = {*bodies, *(site.name for body in every for site in body.sites)}
    cache = pxr.UsdGeom.XformCache()
    named = {str(path) for top in stage.Traverse() for path in named_frame_paths(top)}
    # A frame's tf id need not end as its prim's path does (front_camera/camera_optical on the prim rockchip_h264_camera/camera_link/camera_optical).
    frames = sorted(
        (frame, f"/{path}")
        for frame, path in world_frame_prims(stage).items()
        if f"/{path}" in named
    )
    for frame, path in frames:
        prim = stage.GetPrimAtPath(path)
        if path in taken or frame in taken or not prim or not prim.IsA(pxr.UsdGeom.Xformable):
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
        taken.add(frame)
        body.add_site(
            name=frame,
            rgba=(0, 0, 0, 0),
            pos=list(placed.GetTranslation()),
            quat=[quat.GetReal(), *quat.GetImaginary()],
        )


def compile_world(
    scene: Path, simulated: Iterable[SimulatedRobot] = (), ids: Iterable[str] | None = None
) -> mujoco.MjSpec:
    """The world's MjSpec: what physics needs, so no lights or looks (a view adds those)."""
    return world_and_geoms(scene, simulated, ids)[0]


def world_and_geoms(
    scene: Path, simulated: Iterable[SimulatedRobot] = (), ids: Iterable[str] | None = None
) -> tuple[mujoco.MjSpec, list[Any]]:
    """compile_world, and its geoms (spec_geoms) for whoever goes on to change them."""
    _register_usd_reader(Path(scene))
    robots = list(simulated)
    validate(robots)
    owners = [robot.robot_id for robot in robots] if ids is None else list(ids)

    world = mujoco.MjSpec.from_file(str(scene))
    geoms = spec_geoms(world)
    _apply_sliding_friction(geoms, Path(scene))
    _apply_contact_bits(geoms, Path(scene))
    geoms = _drop_spawn_volumes(world, geoms, Path(scene))
    _add_named_sites(world, Path(scene))
    shorten(world, ids=owners)
    for robot in robots:
        standing = resolved(
            [body.name for body in spec_bodies(world)], f"{robot.robot_id}/{robot.model.root_link}"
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
    _touched_by_people(world, [robot.robot_id for robot in robots if robot.free])
    return world, geoms


def _touched_by_people(spec: mujoco.MjSpec, robot_ids: list[str]) -> None:
    """Every collider of these robots is touched by people (PEOPLE_BIT) too."""
    prefixes = tuple(f"{robot_id}/" for robot_id in robot_ids)
    for body in spec_bodies(spec):
        if prefixes and (body.name or "").startswith(prefixes):
            for geom in body.geoms:
                if geom.contype or geom.conaffinity:
                    geom.conaffinity |= PEOPLE_BIT


def _free_if_unjointed(spec: mujoco.MjSpec, robot_id: str) -> None:
    prefix = f"{robot_id}/"
    for body in spec_bodies(spec):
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
