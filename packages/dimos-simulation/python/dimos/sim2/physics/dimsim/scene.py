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


"""A USD stage's bodies as DimSim's Rapier world reads them: a rigid body is dynamic unless fixed to the world, any other prim fixed."""

import base64
from collections.abc import Iterable, Sequence
from typing import Any

import numpy as np

from dimos.utils.usd_utils.frames import world_frame_prims

# UsdPhysics' default density (water's, kg/m^3), for a body with no mass or density authored.
_USD_PHYSICS_DEFAULT_DENSITY = 1000.0
PURPOSES = ["default", "proxy", "render", "guide"]


def stage_bodies(
    pxr: Any, stage: Any, exclude: Iterable[str] = ()
) -> tuple[list[dict[str, Any]], dict[str, dict[str, str]]]:
    """Every body of the stage and the meshes they use, but those of ``exclude``."""
    cache = pxr.UsdGeom.BBoxCache(pxr.Usd.TimeCode.Default(), PURPOSES)
    owners = tuple(exclude)
    fixed = _fixed_to_world(pxr, stage, owners)
    bodies: dict[str, dict[str, Any]] = {}
    frames: dict[str, Any] = {}
    meshes: dict[str, dict[str, str]] = {}
    for prim in stage.Traverse():
        if not _collides(pxr, prim) or _owned(prim.GetPath().pathString, owners):
            continue
        rigid = _rigid_body(pxr, prim)
        owner = rigid if rigid is not None else prim
        if rigid is not None and rigid.GetPath().pathString in fixed:
            rigid = None
        path = owner.GetPath().pathString
        if path not in bodies:
            pose, frames[path] = _pose(pxr, owner)
            bodies[path] = {"name": path, **pose, "geoms": []}
            if rigid is not None:
                bodies[path]["mass"] = _mass(pxr, rigid, cache)
        geom = _geom(pxr, prim, frames[path], cache, meshes)
        if geom is not None:
            bodies[path]["geoms"].append(geom)
    found = [body for body in bodies.values() if body["geoms"]]
    frames = {path: name for name, path in world_frame_prims(stage).items()}
    for body in found:
        path = body["name"].lstrip("/")
        body["name"] = frames.get(path, path)
    return found, meshes


def _collides(pxr: Any, prim: Any) -> bool:
    """A shape with an enabled UsdPhysics collider; visual-only geometry never blocks anything."""
    return bool(
        prim.IsA(pxr.UsdGeom.Gprim)
        and prim.HasAPI(pxr.UsdPhysics.CollisionAPI)
        and pxr.UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False
    )


def _owned(path: str, owners: Sequence[str]) -> bool:
    return any(f"/{owner}/" in path or path.startswith(f"{owner}/") for owner in owners)


def _fixed_to_world(pxr: Any, stage: Any, owners: Sequence[str]) -> set[str]:
    """The bodies an enabled fixed joint holds to the world (either end empty or in no rigid body); a joint between scene bodies is refused."""
    fixed = set()
    for prim in stage.Traverse():
        if not prim.IsA(pxr.UsdPhysics.Joint) or _owned(prim.GetPath().pathString, owners):
            continue
        joint = pxr.UsdPhysics.Joint(prim)
        if joint.GetJointEnabledAttr().Get() is False:
            continue
        ends = [
            _rigid_body(pxr, stage.GetPrimAtPath(targets[0])) if targets else None
            for targets in (joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets())
        ]
        moving = [end.GetPath().pathString for end in ends if end is not None]
        if prim.IsA(pxr.UsdPhysics.FixedJoint) and len(moving) == 1:
            fixed.update(moving)
        elif not all(_owned(path, owners) for path in moving):
            raise ValueError(
                f"{prim.GetPath()} joins {moving}: the dimsim world has only free bodies and "
                f"bodies fixed to the world, no joint between bodies"
            )
    return fixed


def _rigid_body(pxr: Any, prim: Any) -> Any:
    """The enabled rigid body that moves ``prim``; a disabled one is static, as UsdPhysics defines it."""
    while prim and not prim.IsPseudoRoot():
        if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            enabled = pxr.UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get()
            return None if enabled is False else prim
        prim = prim.GetParent()
    return None


def _pose(pxr: Any, prim: Any) -> tuple[dict[str, Any], Any]:
    world = pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default())
    placed = pxr.Gf.Transform(world)
    translation = placed.GetTranslation()
    quat = placed.GetRotation().GetQuat()
    rigid = pxr.Gf.Matrix4d().SetRotate(quat) * pxr.Gf.Matrix4d().SetTranslate(translation)
    return (
        {"pos": [float(v) for v in translation], "quat": _xyzw(quat)},
        rigid.GetInverse(),
    )


def _geom(pxr: Any, prim: Any, inverse: Any, cache: Any, meshes: dict[str, Any]) -> Any:
    local = (
        pxr.UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default())
        * inverse
    )
    placed = pxr.Gf.Transform(local)
    name = prim.GetPath().pathString
    shape = _shape(pxr, prim, [abs(float(v)) for v in placed.GetScale()], meshes, name)
    if shape is not None:
        return {
            "name": name,
            "pos": [float(v) for v in placed.GetTranslation()],
            "quat": _xyzw(placed.GetRotation().GetQuat()),
            **shape,
        }
    aligned = cache.ComputeWorldBound(prim).Transform(inverse).ComputeAlignedRange()
    if aligned.IsEmpty():
        return None
    low, high = np.array(aligned.GetMin()), np.array(aligned.GetMax())
    return {
        "name": name,
        "pos": ((low + high) / 2).tolist(),
        "quat": [0.0, 0.0, 0.0, 1.0],
        "type": "box",
        "size": ((high - low) / 2).tolist(),
    }


def _shape(
    pxr: Any, prim: Any, scale: list[float], meshes: dict[str, Any], name: str
) -> dict[str, Any] | None:
    sx, sy, sz = scale
    if prim.IsA(pxr.UsdGeom.Cube):
        half = float(pxr.UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0) / 2
        return {"type": "box", "size": [half * sx, half * sy, half * sz]}
    if prim.IsA(pxr.UsdGeom.Sphere):
        radius = float(pxr.UsdGeom.Sphere(prim).GetRadiusAttr().Get() or 1.0)
        return {"type": "sphere", "size": [radius * max(scale)]}
    for schema, kind in ((pxr.UsdGeom.Capsule, "capsule"), (pxr.UsdGeom.Cylinder, "cylinder")):
        if not prim.IsA(schema):
            continue
        shaped = schema(prim)
        if str(shaped.GetAxisAttr().Get() or "Z") != "Z":
            return None
        radius = float(shaped.GetRadiusAttr().Get() or 1.0) * max(sx, sy)
        half = float(shaped.GetHeightAttr().Get() or 1.0) / 2 * sz
        return {"type": kind, "size": [radius, half]}
    if prim.IsA(pxr.UsdGeom.Plane):
        plane = pxr.UsdGeom.Plane(prim)
        if str(plane.GetAxisAttr().Get() or "Z") != "Z":
            return None
        width = float(plane.GetWidthAttr().Get() or 0.0) / 2 * sx
        length = float(plane.GetLengthAttr().Get() or 0.0) / 2 * sy
        return {"type": "plane", "size": [width, length, 0.0]}
    if prim.IsA(pxr.UsdGeom.Mesh):
        mesh = _trimesh(pxr, prim, scale)
        if mesh is None:
            return None
        meshes[name] = mesh
        return {"type": "mesh", "size": [0.0, 0.0, 0.0], "mesh": name}
    return None


def _trimesh(pxr: Any, prim: Any, scale: list[float]) -> dict[str, str] | None:
    mesh = pxr.UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get() or [], dtype="<f4")
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=np.int64)
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=np.int64)
    if points.size == 0 or counts.size == 0:
        return None
    triangles = []
    at = 0
    for count in counts:
        fan = indices[at : at + count]
        at += count
        for corner in range(1, len(fan) - 1):
            triangles.append((fan[0], fan[corner], fan[corner + 1]))
    if not triangles:
        return None
    scaled = (points * np.asarray(scale, dtype="<f4")).astype("<f4")
    return {
        "vertices": base64.b64encode(scaled.tobytes()).decode(),
        "faces": base64.b64encode(np.asarray(triangles, dtype="<u4").tobytes()).decode(),
    }


def _mass(pxr: Any, prim: Any, cache: Any) -> float:
    """Its authored mass, else, as UsdPhysics computes it, its density (or the default) times its volume, here its bounding box's."""
    own = pxr.UsdPhysics.MassAPI(prim).GetMassAttr()
    if own and own.HasAuthoredValue() and float(own.Get() or 0.0) > 0:
        return float(own.Get())
    total = 0.0
    for child in pxr.Usd.PrimRange(prim):
        attribute = pxr.UsdPhysics.MassAPI(child).GetMassAttr()
        if attribute and attribute.HasAuthoredValue():
            total += float(attribute.Get() or 0.0)
    if total > 0:
        return total
    density_attribute = pxr.UsdPhysics.MassAPI(prim).GetDensityAttr()
    density = float(density_attribute.Get() or 0.0) if density_attribute else 0.0
    size = cache.ComputeWorldBound(prim).ComputeAlignedRange().GetSize()
    volume = float(np.prod([max(float(side), 0.0) for side in size]))
    return (density if density > 0 else _USD_PHYSICS_DEFAULT_DENSITY) * volume


def _xyzw(quat: Any) -> list[float]:
    imaginary = quat.GetImaginary()
    return [float(imaginary[0]), float(imaginary[1]), float(imaginary[2]), float(quat.GetReal())]
