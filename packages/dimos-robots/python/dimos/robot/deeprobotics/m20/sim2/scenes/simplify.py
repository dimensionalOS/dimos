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

"""A big scene cut down to what MuJoCo's USD reader can load: a square around a spot, flat colors instead of textures. MuJoCo's USD reader (sim2's physics, and the camera renderer through it) loads every mesh and texture of a scene. A whole city block (20k visual meshes, 10M vertices, 300 textures) took it past 19 GB before it finished. So the scene here keeps only what lies in a square around a spot (a mesh crossing the square's edge keeps the faces inside it), gives every surface its material's mean color (each texture's mean, times its tint) instead of its textures, de-instances, and writes one flattened ``.usdc``; the collision prims, lights and the sky are kept as they are."""

from __future__ import annotations

from dataclasses import dataclass
from functools import cache
import io
from pathlib import Path
import re
from typing import Any
import zipfile

import numpy as np
from numpy.typing import NDArray
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.sim2.constants import (
    MESH_MIN_POINTS,
    SRGB_GAMMA,
    SRGB_LINEAR_CUTOFF,
    SRGB_LINEAR_SLOPE,
    SRGB_OFFSET,
)
from dimos.robot.deeprobotics.m20.sim2.scenes.colliders import ColliderPolicy, simplify_colliders
from dimos.robot.deeprobotics.m20.sim2.scenes.spawn import Spawn
from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


@dataclass(frozen=True)
class Simplification:
    """What to keep of a scene: a square of ``half_size_m`` around ``center`` (x, y), its spawn points replaced by ``spawns``."""

    center: tuple[float, float]
    half_size_m: float
    spawns: tuple[Spawn, ...]
    # The prim holding the scene's spawn points, emptied before ``spawns`` are added.
    spawns_root: str
    # Colors are rounded to this step (0..1), so surfaces of one color share one material.
    color_step: float = 1 / 48
    # Prims whose subtree is dropped whole (paths, matched as prefixes).
    drop: tuple[str, ...] = ()
    # Surface roughness of the flat stand-in materials; lower it for scenes that should look glossy (wet streets, polished floors).
    roughness: float = 0.8
    # Metal sheen of the flat stand-in materials; raise it for scenes whose looks need metal sheen.
    metallic: float = 0.0
    # Meshes this big or bigger that cross the square's edge keep only their faces inside it (smaller ones are kept whole); lower it to clip more meshes for a lighter scene.
    clip_min_points: int = 64
    # A path (x, y points) the scene is kept along: prims farther than corridor_m from every point are dropped too (empty: the square alone).
    corridor: tuple[tuple[float, float], ...] = ()
    corridor_m: float = 0.0
    keep_lights: bool = True
    # Visual meshes are merged per material and per square of this size (m), as a ray or a draw costs per mesh; 0 keeps them.
    merge_cell_m: float = 0.0
    # How closely a kept corridor follows the recorded walk (m, one kept point at least this far from the last); 0 defaults to half a merge cell.
    walk_spacing_m: float = 0.0
    # The colliders' simple shapes (see colliders.py); None keeps the scene's colliders as they are.
    colliders: ColliderPolicy | None = None
    # The built scene's top prim, when the source's would collide with a frame the nav stack owns (Pim's AIC names its top "world"): the source's top is referenced under this name, so every frame moves under it; empty keeps the source's.
    root_name: str = ""
    # Frames the nav stack names itself (the M20's world and map frames): the built scene's top prim (its root frame) may not take one.
    nav_frames: frozenset[str] = frozenset({constants.WORLD_FRAME, constants.MAP_FRAME})
    # False drops every visual mesh, material and light, keeping only SimColliders: MuJoCo and a lidar's raycaster need nothing else, and skipping materials and merging makes the file physics loads a fraction of the size.
    visuals: bool = True
    # How deep a scene's objects are (path elements: /scene/group/object is 3). A guide "collider" (an editor's proxy) collides only when its object has no collider of its own; set it to a scene's object level, or 0 to always collide guides.
    object_depth: int = 3
    # This scene source's naming for editor guide colliders: a guide prim whose name starts with it is a collider, any other guide is dropped.
    guide_collider_prefix: str = "collider"


def _srgb_to_linear(color: NDArray[np.float64]) -> NDArray[np.float64]:
    return np.where(
        color <= SRGB_LINEAR_CUTOFF,
        color / SRGB_LINEAR_SLOPE,
        ((color + SRGB_OFFSET) / (1 + SRGB_OFFSET)) ** SRGB_GAMMA,
    )


@cache
def _texture_mean(resolved: str, linear: bool) -> tuple[float, float, float]:
    """A texture's mean color (linear), read from a file or from inside a .usdz (``archive.usdz[inner/path.png]``)."""
    from PIL import Image, ImageStat

    match = re.fullmatch(r"(.*\.usdz)\[(.*)\]", resolved)
    if match:
        with zipfile.ZipFile(match[1]) as archive:
            data = archive.read(match[2])
    else:
        data = Path(resolved).read_bytes()
    image = Image.open(io.BytesIO(data)).convert("RGB")
    # Every pixel's mean, from the image's histogram, so a large texture needs no copy.
    mean = np.asarray(ImageStat.Stat(image).mean, dtype=np.float64) / np.iinfo(np.uint8).max
    rgb = mean if linear else _srgb_to_linear(mean)
    return float(rgb[0]), float(rgb[1]), float(rgb[2])


def _primvar_value(prim: Any, name: str, fallback: object) -> NDArray[np.float64] | None:
    primvar = UsdGeom.PrimvarsAPI(prim).FindPrimvarWithInheritance(name)
    value = primvar.Get() if primvar and primvar.HasValue() else fallback
    if value is None:
        return None
    array = np.asarray(value, dtype=np.float64)
    if array.ndim == 2:
        array = array.mean(0)
    return array.reshape(-1)


def _input_value(
    shader_input: Any, prim: Any, seen: frozenset[str] = frozenset()
) -> NDArray[np.float64] | None:
    """A shader input's value on ``prim``: a constant, a primvar reader's value there, or a texture's mean (scale and bias applied); a shader met again (a looped graph) is unreadable."""
    if not shader_input.HasConnectedSource():
        value = shader_input.Get()
        return None if value is None else np.asarray(value, dtype=np.float64).reshape(-1)
    source, output_name, _ = shader_input.GetConnectedSource()
    path = str(source.GetPrim().GetPath())
    if path in seen:
        return None
    seen = seen | {path}
    shader = UsdShade.Shader(source.GetPrim())
    kind = str(shader.GetIdAttr().Get() or "")
    if kind.startswith("UsdPrimvarReader"):
        varname = shader.GetInput("varname")
        fallback = shader.GetInput("fallback")
        return _primvar_value(
            prim,
            str(varname.Get()) if varname else "",
            fallback.Get() if fallback else None,
        )
    if kind == "UsdUVTexture":
        asset = shader.GetInput("file").Get() if shader.GetInput("file") else None
        if asset is None or not asset.resolvedPath:
            return None
        space = shader.GetInput("sourceColorSpace")
        linear = space is not None and space.Get() == "raw"
        try:
            rgb = np.array(_texture_mean(asset.resolvedPath, linear))
        except (OSError, KeyError, ValueError) as error:
            logger.warning(
                "texture unreadable, its surface gets its tint alone",
                texture=asset.resolvedPath,
                error=str(error),
            )
            rgb = np.ones(3)
        texel = np.r_[rgb, 1.0]
        scale = shader.GetInput("scale")
        bias = shader.GetInput("bias")
        scaled = _input_value(scale, prim, seen) if scale else None
        biased = _input_value(bias, prim, seen) if bias else None
        if scaled is not None:
            texel = texel * np.resize(np.r_[scaled, np.ones(4)][:4], 4)
        if biased is not None:
            texel = texel + np.resize(np.r_[biased, np.zeros(4)][:4], 4)
        channels = {"r": [0], "g": [1], "b": [2], "a": [3], "rgb": [0, 1, 2]}.get(
            output_name, [0, 1, 2]
        )
        picked: NDArray[np.float64] = texel[channels]
        return picked
    return None


def surface_material(prim: Any) -> bool:
    """Whether ``prim`` has a material bound: a surface its scene shows."""
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    return bool(material)


def surface_color(prim: Any) -> tuple[float, float, float] | None:
    """The mean diffuse color ``prim`` shows through its bound material, None without one."""
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if not material:
        return None
    surface = material.ComputeSurfaceSource()[0]
    if not surface:
        return None
    diffuse = surface.GetInput("diffuseColor")
    value = _input_value(diffuse, prim) if diffuse else None
    if value is None or value.size < 3 or not np.isfinite(value[:3]).all():
        return None
    rgb = np.clip(value[:3], 0.0, 1.0)
    return float(rgb[0]), float(rgb[1]), float(rgb[2])


def _clip_mesh(
    mesh: Any, world: NDArray[np.float64], low: NDArray[np.float64], high: NDArray[np.float64]
) -> bool:
    """Keep only the faces of ``mesh`` with every vertex in the square (x, y within low..high), its points reindexed; False when none is left."""
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
    placed = points @ world[:3, :3] + world[3, :3]
    inside = np.asarray(((placed[:, :2] >= low) & (placed[:, :2] <= high)).all(1), dtype=bool)
    face_of = np.repeat(np.arange(len(counts)), counts)
    keep_face = np.ones(len(counts), dtype=bool)
    np.logical_and.at(keep_face, face_of, inside[indices])
    keep_corner = keep_face[face_of]
    used = np.unique(indices[keep_corner])
    if not keep_face.any() or len(used) < MESH_MIN_POINTS:
        return False
    remap = np.full(len(points), -1, dtype=np.int64)
    remap[used] = np.arange(len(used))
    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points[used].astype(np.float32)))
    mesh.GetFaceVertexCountsAttr().Set(counts[keep_face].astype(np.int32).tolist())
    mesh.GetFaceVertexIndicesAttr().Set(remap[indices[keep_corner]].astype(np.int32).tolist())
    mesh.GetExtentAttr().Clear()
    return True


def _too_few_points(prim: Any) -> bool:
    if not prim.IsA(UsdGeom.Mesh):
        return False
    points = UsdGeom.Mesh(prim).GetPointsAttr().Get()
    return points is None or len(points) < MESH_MIN_POINTS


def _drop_primvars(prim: Any) -> None:
    """Remove every texture coordinate, non-constant primvar and normal (their sizes follow the faces clipping changed)."""
    api = UsdGeom.PrimvarsAPI(prim)
    for primvar in api.GetPrimvars():
        texcoord = primvar.GetTypeName().role == Sdf.ValueTypeNames.TexCoord2f.role
        if texcoord or primvar.GetInterpolation() != UsdGeom.Tokens.constant:
            api.RemovePrimvar(primvar.GetPrimvarName())
    if prim.IsA(UsdGeom.Mesh):
        prim.RemoveProperty("normals")


def _is_visual_mesh(prim: Usd.Prim) -> bool:
    """A mesh that only shows: a collider turned off (see _sort_geometry)."""
    enabled = prim.GetAttribute("physics:collisionEnabled")
    return prim.IsA(UsdGeom.Mesh) and bool(enabled) and enabled.Get() is False


def _merge_visuals(stage: Usd.Stage, root: Sdf.Path, cell_m: float) -> int:
    """Replace the visual meshes with one per (material, square of ``cell_m``) under ``root``/SimMerged, their points baked into root's frame; returns how many."""
    xforms = UsdGeom.XformCache()
    root_from_world = np.linalg.inv(
        np.asarray(xforms.GetLocalToWorldTransform(stage.GetPrimAtPath(root)))
    )
    groups: dict[
        tuple[str, int, int], list[tuple[NDArray[np.float64], NDArray[np.int64], NDArray[np.int64]]]
    ] = {}
    merged: list[Sdf.Path] = []
    for prim in stage.Traverse():
        if (
            not _is_visual_mesh(prim)
            or not UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.inherited
        ):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=np.int64)
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=np.int64)
        if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
            starts = np.r_[0, np.cumsum(counts)[:-1]]
            indices = np.concatenate(
                [
                    indices[start : start + count][::-1]
                    for start, count in zip(starts, counts, strict=True)
                ]
            )
        world = (
            np.asarray(xforms.GetLocalToWorldTransform(prim), dtype=np.float64) @ root_from_world
        )
        placed = points @ world[:3, :3] + world[3, :3]
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        middle = placed.mean(0)
        key = (
            str(material.GetPath()) if material else "",
            int(middle[0] // cell_m),
            int(middle[1] // cell_m),
        )
        groups.setdefault(key, []).append((placed, counts, indices))
        merged.append(prim.GetPath())
    with Sdf.ChangeBlock():
        for path in merged:
            stage.RemovePrim(path)
    holder = root.AppendChild("SimMerged")
    UsdGeom.Scope.Define(stage, holder)
    for group_index, ((material_path, _, _), parts) in enumerate(sorted(groups.items())):
        offsets = np.cumsum([0] + [len(part_points) for part_points, _, _ in parts[:-1]])
        mesh = UsdGeom.Mesh.Define(stage, holder.AppendChild(f"m{group_index:05d}"))
        mesh.CreatePointsAttr(
            Vt.Vec3fArray.FromNumpy(
                np.concatenate([part_points for part_points, _, _ in parts]).astype(np.float32)
            )
        )
        mesh.CreateFaceVertexCountsAttr(
            np.concatenate([part_counts for _, part_counts, _ in parts]).astype(np.int32).tolist()
        )
        mesh.CreateFaceVertexIndicesAttr(
            np.concatenate(
                [
                    part_indices + offset
                    for (_, _, part_indices), offset in zip(parts, offsets, strict=True)
                ]
            )
            .astype(np.int32)
            .tolist()
        )
        mesh.CreateDoubleSidedAttr(True)
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        prim = mesh.GetPrim()
        if material_path:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                UsdShade.Material(stage.GetPrimAtPath(material_path))
            )
        _sort_geometry(prim)
    return len(groups)


def _drop_class_templates(stage: Usd.Stage) -> int:
    """Remove every USD ``class`` prim (and everything under it): an asset-template library a scene's instances ``inherits`` from, which ``Usd.Stage.Flatten()`` bakes onto each instance but still writes out verbatim alongside them. Invisible to a plain traversal (``class`` makes a prim and its subtree abstract), so cheap scenes of a few hundred shapes can carry the whole unused library (every car, tree and hydrant's full source mesh) if nothing removes it. Returns how many template roots were removed."""
    roots: list[Sdf.Path] = []

    def scan(prim: Usd.Prim) -> None:
        if prim.IsAbstract():
            roots.append(prim.GetPath())
            return
        for child in prim.GetFilteredChildren(Usd.PrimAllPrimsPredicate):
            scan(child)

    scan(stage.GetPseudoRoot())
    with Sdf.ChangeBlock():
        for path in roots:
            stage.RemovePrim(path)
    return len(roots)


def _is_empty_group(prim: Any) -> bool:
    """Whether ``prim`` is an Xform or Scope with no children left and nothing authored of its own but where it sits and (if it once instanced a dropped visual) how that visual was tinted: the object hierarchy a dropped visual or a moved collider left behind, safe to drop. ``purpose``/``visibility``/``proxyPrim`` are every Imageable's built-ins (present, Imageable's schema default, on any prim of the type whether or not anyone set them), so only an authored value on one counts as content; a primvar is shading data, meaningless once its geometry is gone."""
    # an untyped prim (bare "def") is as much a plain group as an Xform or a Scope.
    if prim.GetChildren() or prim.GetTypeName() not in ("", "Xform", "Scope"):
        return False
    for name in prim.GetPropertyNames():
        if name.startswith("xformOp") or name.startswith("primvars:"):
            continue
        attribute = prim.GetAttribute(name)
        if attribute and attribute.HasAuthoredValue():
            return False
    return True


def _prune_empty_groups(stage: Usd.Stage, root: Sdf.Path) -> int:
    """Remove every empty group under ``root`` (not ``root`` itself), bottom-up until none are left (a parent left empty by this round's removals is next round's); returns how many."""
    removed = 0
    while True:
        empties = [
            prim.GetPath()
            for prim in stage.Traverse()
            if prim.GetPath() != root and _is_empty_group(prim)
        ]
        if not empties:
            return removed
        with Sdf.ChangeBlock():
            for path in empties:
                stage.RemovePrim(path)
        removed += len(empties)


def _drop_non_colliders(stage: Usd.Stage, holder: Sdf.Path) -> int:
    """Remove every Gprim outside ``holder`` (MuJoCo and a collider raycaster need nothing else); returns how many."""
    dropped = [
        prim.GetPath()
        for prim in stage.Traverse()
        if prim.IsA(UsdGeom.Gprim) and not str(prim.GetPath()).startswith(str(holder) + "/")
    ]
    with Sdf.ChangeBlock():
        for path in dropped:
            stage.RemovePrim(path)
    return len(dropped)


def _objects_with_colliders(stage: Any, depth: int) -> set[str]:
    """The paths of the objects (each prim's ancestor ``depth`` path elements deep) that hold an authored collider."""
    objects: set[str] = set()
    if depth <= 0:
        return objects
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI) and prim.GetPath().pathElementCount > depth:
            objects.add(_object_of(prim, depth))
    return objects


def _object_of(prim: Any, depth: int) -> str:
    path = prim.GetPath()
    while path.pathElementCount > depth:
        path = path.GetParentPath()
    return str(path)


def _sort_geometry(
    prim: Any, collided: set[str] | None = None, depth: int = 0, guide_prefix: str | None = None
) -> bool:
    """Colliders (PhysicsCollisionAPI, guide-purpose or not, or an unmarked guide-purpose collider the scene's own loader collided with, when its object has no collider of its own: ``collided`` holds those that do, objects ``depth`` deep) collide and are hidden (MuJoCo group 3); every other surface only shows (group 0, which lidars see too). False for any other guide, to drop."""
    purpose = UsdGeom.Imageable(prim).ComputePurpose()
    if purpose == UsdGeom.Tokens.guide and prim.HasAPI(UsdPhysics.CollisionAPI):
        # a scene's own collision proxy (Pim's AIC authors every collider so): a collider, whatever it is named
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.default_)
    elif purpose == UsdGeom.Tokens.guide:
        if guide_prefix is None or not prim.GetName().startswith(guide_prefix):
            return False
        # an editor's rough proxy (a tree's crown envelope to the ground) beside an object's own collider would block what the object leaves open
        if collided and _object_of(prim, depth) in collided:
            return False
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.default_)
    if prim.HasAPI(UsdPhysics.CollisionAPI):
        # MuJoCo's USD reader reads a collider's group through MjcCollisionAPI.
        prim.AddAppliedSchema("MjcCollisionAPI")
        prim.CreateAttribute("mjc:group", Sdf.ValueTypeNames.Int, custom=False).Set(COLLISION_GROUP)
        return True
    if prim.IsA(UsdGeom.Mesh):
        # MuJoCo weighs every mesh, and refuses a flat one's volume: a shell's weight. MjcMeshCollisionAPI holds that setting but makes the mesh a collider, so its collisions are turned off again (it stays a surface MuJoCo imports without contacts, as it read the mesh without the schema).
        prim.AddAppliedSchema("MjcMeshCollisionAPI")
        prim.CreateAttribute("mjc:inertia", Sdf.ValueTypeNames.Token, custom=False).Set("shell")
        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    return True


class _Corridor:
    """Whether an xy box comes within ``width`` of a path's points; with no path, every box does."""

    def __init__(self, path: tuple[tuple[float, float], ...], width: float) -> None:
        from scipy.spatial import cKDTree

        self._tree = cKDTree(np.asarray(path, dtype=np.float64)) if path else None
        self._width = width

    def reaches(self, lo: NDArray[np.float64], hi: NDArray[np.float64]) -> bool:
        if self._tree is None:
            return True
        # the box's nearest point to each path point is within its half diagonal of its middle
        middle, half = (lo + hi) / 2, float(np.linalg.norm(hi - lo)) / 2
        return bool(self._tree.query_ball_point(middle, self._width + half, return_length=True))


def simplify_scene(source: Path, out: Path, how: Simplification) -> dict[str, int]:
    """Write ``source`` cut down as ``how`` says into the folder ``out`` (scene.usda naming geometry.usdc), returning counts of what was kept and dropped."""
    original = Usd.Stage.Open(str(source))
    # Colors are read on the original stage, whose texture paths resolve into the source (and its archive).
    for prim in original.Traverse():
        if prim.IsInstanceable():
            prim.SetInstanceable(False)
    low = np.asarray(how.center) - how.half_size_m
    high = np.asarray(how.center) + how.half_size_m
    bbox = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [
            UsdGeom.Tokens.default_,
            UsdGeom.Tokens.render,
            UsdGeom.Tokens.proxy,
            UsdGeom.Tokens.guide,
        ],
    )
    xforms = UsdGeom.XformCache()
    near = _Corridor(how.corridor, how.corridor_m)
    counts = {"dropped": 0, "clipped": 0, "kept_gprims": 0, "materials": 0, "lights": 0}
    remove: list[str] = []
    colors: dict[str, tuple[float, float, float]] = {}
    clip: list[str] = []
    shown: list[str] = []
    iterator = iter(Usd.PrimRange(original.GetPseudoRoot()))
    for prim in iterator:
        path = str(prim.GetPath())
        if any(path == d or path.startswith(d + "/") for d in how.drop):
            remove.append(path)
            iterator.PruneChildren()
            continue
        if prim.IsA(UsdShade.Material) or prim.IsA(UsdShade.Shader):
            iterator.PruneChildren()
            continue
        if prim.HasAPI(UsdLux.LightAPI) or str(prim.GetTypeName()).endswith("Light"):
            if not how.visuals or not how.keep_lights:
                remove.append(path)
            elif not prim.IsA(UsdLux.DomeLight):
                where = np.asarray(xforms.GetLocalToWorldTransform(prim).ExtractTranslation())[:2]
                if ((where < low) | (where > high)).any() or not near.reaches(where, where):
                    remove.append(path)
                    continue
            counts["lights"] += 1
            continue
        if not prim.IsA(UsdGeom.Imageable) or prim.IsPseudoRoot():
            continue
        box = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            continue
        lo, hi = np.asarray(box.GetMin())[:2], np.asarray(box.GetMax())[:2]
        if (hi < low).any() or (lo > high).any() or not near.reaches(lo, hi):
            remove.append(path)
            counts["dropped"] += 1
            iterator.PruneChildren()
            continue
        if not prim.IsA(UsdGeom.Gprim):
            continue
        counts["kept_gprims"] += 1
        if how.visuals:
            color = surface_color(prim)
            if color is not None:
                colors[path] = color
            if prim.HasAPI(UsdPhysics.CollisionAPI) and surface_material(prim):
                shown.append(path)
            if prim.IsA(UsdGeom.Mesh) and ((lo < low).any() or (hi > high).any()):
                clip.append(path)

    logger.info("scene crop chosen", **counts, crossing_edge=len(clip))
    flat = Usd.Stage.Open(original.Flatten())
    counts["dropped_templates"] = _drop_class_templates(flat)
    with Sdf.ChangeBlock():
        for path in remove:
            flat.RemovePrim(path)
    # Every surface gets a shared flat material of its rounded mean color; the old looks go.
    root = flat.GetDefaultPrim()
    looks_path = root.GetPath().AppendChild("SimLooks")
    old_looks = [
        prim.GetPath()
        for prim in flat.Traverse()
        if prim.IsA(UsdShade.Material) and not str(prim.GetPath()).startswith(str(looks_path))
    ]
    with Sdf.ChangeBlock():
        for path in old_looks:
            flat.GetRootLayer().GetPrimAtPath(path) and flat.RemovePrim(path)
    materials: dict[tuple[int, ...], Any] = {}
    step = how.color_step
    for path, color in colors.items():
        prim = flat.GetPrimAtPath(path)
        if not prim:
            continue
        key = tuple(round(c / step) for c in color)
        if key not in materials:
            name = "c_{}_{}_{}".format(*key)
            material = UsdShade.Material.Define(flat, looks_path.AppendChild(name))
            shader = UsdShade.Shader.Define(flat, material.GetPath().AppendChild("surface"))
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
                Gf.Vec3f(*(min(1.0, k * step) for k in key))
            )
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(how.roughness)
            shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(how.metallic)
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            materials[key] = material
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(materials[key])
    counts["materials"] = len(materials)
    # A collider with a material of its own (a door, a planter's pot) is a surface too, but colliders are hidden (and replaced when simplified): it keeps a shown copy beside it.
    for path in shown:
        prim = flat.GetPrimAtPath(path)
        if not prim:
            continue
        copy = prim.GetPath().GetParentPath().AppendChild(prim.GetName() + "_shown")
        Sdf.CopySpec(flat.GetRootLayer(), prim.GetPath(), flat.GetRootLayer(), copy)
        surface = flat.GetPrimAtPath(copy)
        for schema in surface.GetAppliedSchemas():
            if "Collision" in schema:
                surface.RemoveAppliedSchema(schema)
        for name in surface.GetPropertyNames():
            if name.startswith(("physics:", "physx", "mjc:", "newton:")):
                surface.RemoveProperty(name)
        if path in clip:
            clip.append(str(copy))
    counts["shown_colliders"] = len(shown)
    guides = []
    collided = _objects_with_colliders(flat, how.object_depth)
    for prim in list(flat.Traverse()):
        if prim.IsA(UsdGeom.Gprim):
            binding = prim.GetRelationship("material:binding")
            if binding and not any(
                str(t).startswith(str(looks_path)) for t in binding.GetTargets()
            ):
                binding.ClearTargets(True)
            _drop_primvars(prim)
            if not _sort_geometry(
                prim, collided, how.object_depth, how.guide_collider_prefix
            ) or _too_few_points(prim):
                guides.append(prim.GetPath())
    # Guides (helpers a scene editor draws) would be imported as surfaces (the spawn points' volumes are added back), and MuJoCo refuses a mesh of under 4 points.
    for path in guides:
        flat.RemovePrim(path)
    counts["guides_or_specks_dropped"] = len(guides)
    flat_xforms = UsdGeom.XformCache()
    for path in clip:
        prim = flat.GetPrimAtPath(path)
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get() if mesh else None
        if points is None or len(points) < how.clip_min_points:
            continue
        world = np.asarray(flat_xforms.GetLocalToWorldTransform(prim), dtype=np.float64)
        if _clip_mesh(mesh, world, low, high):
            counts["clipped"] += 1
        else:
            flat.RemovePrim(prim.GetPath())
    holder = root.GetPath().AppendChild("SimColliders")
    if how.colliders is not None:
        # the shapes are placed in world: their holder undoes the root's own placement
        placed = UsdGeom.Xform.Define(flat, holder)
        root_to_world = UsdGeom.XformCache().GetLocalToWorldTransform(root)
        placed.AddTransformOp().Set(root_to_world.GetInverse())
        counts.update(simplify_colliders(flat, holder, how.colliders, low, high))
    if how.visuals and how.merge_cell_m > 0:
        counts["merged_into"] = _merge_visuals(flat, root.GetPath(), how.merge_cell_m)
    if not how.visuals:
        counts["visuals_dropped"] = _drop_non_colliders(flat, holder)
    # A file the flattened layer still names is a path into the source (the sky's texture): sim2 serves no such file. Every spec of the layer, the flattened instance prototypes (which a stage traversal skips) included.
    named_files: list[Sdf.Path] = []

    def find_files(path: Sdf.Path) -> None:
        spec = flat.GetRootLayer().GetObjectAtPath(path)
        if isinstance(spec, Sdf.AttributeSpec) and spec.typeName in (
            Sdf.ValueTypeNames.Asset,
            Sdf.ValueTypeNames.AssetArray,
        ):
            named_files.append(path)

    flat.GetRootLayer().Traverse(Sdf.Path.absoluteRootPath, find_files)
    for path in named_files:
        owner = flat.GetRootLayer().GetPrimAtPath(path.GetPrimPath())
        owner.RemoveProperty(owner.properties[path.name])
    flat.RemovePrim(how.spawns_root)
    counts["pruned_groups"] = _prune_empty_groups(flat, root.GetPath())
    out.mkdir(parents=True, exist_ok=True)
    top_name = how.root_name or root.GetName()
    if top_name in how.nav_frames:
        raise ValueError(
            f"the built scene's top prim would be {top_name!r}, a frame the nav stack owns: "
            "set the Simplification's root_name so the scene's frames move under another name"
        )
    counts["hull_meshes_moved"] = _move_collider_meshes(flat, out)
    flat.GetRootLayer().Export(str(out / GEOMETRY))
    _write_skeleton(out, root.GetPath(), how)
    logger.info("scene written", out=str(out), **counts)
    return counts


# The heavy layer and the light one naming it (with the spawn points, which are read from it without composing).
GEOMETRY = "geometry.usdc"
SCENE = "scene.usda"
# The collider meshes' geometry, which the geometry layer references.
HULLS = "hulls.usdc"


# A collider mesh's geometry arrays, which a layer holding physics may not hold itself (sim2's skeleton check).
_MESH_DATA = ("points", "faceVertexCounts", "faceVertexIndices")


def _move_collider_meshes(flat: Any, out: Path) -> int:
    """Move each collider mesh's geometry into ``out/HULLS`` (one prim per mesh), referenced from where it was, so the geometry layer keeps only the collider; the count moved."""
    layer = flat.GetRootLayer()
    hulls = Sdf.Layer.CreateAnonymous(".usdc")
    moved = 0
    for prim in list(flat.Traverse()):
        if not (prim.IsA(UsdGeom.Mesh) and prim.HasAPI(UsdPhysics.CollisionAPI)):
            continue
        spec = layer.GetPrimAtPath(prim.GetPath())
        if spec is None or not all(name in spec.attributes for name in _MESH_DATA):
            continue
        name = f"mesh{moved:05d}"
        target = Sdf.CreatePrimInLayer(hulls, Sdf.Path(f"/{name}"))
        target.specifier = Sdf.SpecifierDef
        target.typeName = "Mesh"
        for attribute in _MESH_DATA:
            Sdf.CopySpec(
                layer, spec.attributes[attribute].path, hulls, target.path.AppendProperty(attribute)
            )
            spec.RemoveProperty(spec.attributes[attribute])
        prim.GetReferences().AddReference(f"./{HULLS}", Sdf.Path(f"/{name}"))
        moved += 1
    hulls.Export(str(out / HULLS))
    return moved


def _write_skeleton(out: Path, root: Any, how: Simplification) -> None:
    """``out/scene.usda``: the geometry layer referenced under its root prim, the physics scene and the spawn points."""
    stage = Usd.Stage.CreateNew(str(out / SCENE))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    top_path = Sdf.Path(f"/{how.root_name}") if how.root_name else root
    top = UsdGeom.Xform.Define(stage, top_path).GetPrim()
    top.GetReferences().AddReference(f"./{GEOMETRY}", root)
    stage.SetDefaultPrim(top)
    UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    _add_spawns(stage, how)
    stage.GetRootLayer().Save()


def _add_spawns(stage: Any, how: Simplification) -> None:
    UsdGeom.Xform.Define(stage, how.spawns_root)
    for spawn in how.spawns:
        xform = UsdGeom.Xform.Define(stage, spawn.path)
        prim = xform.GetPrim()
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["DimosSpawnAPI"]))
        xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*spawn.translate))
        xform.AddRotateZOp().Set(spawn.yaw_deg)
        volume = UsdGeom.Cube.Define(stage, Sdf.Path(spawn.path).AppendChild("volume"))
        volume.CreatePurposeAttr(UsdGeom.Tokens.guide)
        volume.CreateSizeAttr(1.0)
        low, high = np.asarray(spawn.low), np.asarray(spawn.high)
        volume.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*((low + high) / 2)))
        volume.AddScaleOp().Set(Gf.Vec3f(*(high - low)))
