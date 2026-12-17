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

from dimos.packages.sim2.protocols.names import short_names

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
        if (
            not prim.IsA(pxr.UsdGeom.Gprim)
            or _owned(prim.GetPath().pathString, owners)
            or is_guide(pxr, prim)
        ):
            continue
        rigid = rigid_body(pxr, prim)
        owner = rigid if rigid is not None else prim
        if rigid is not None and rigid.GetPath().pathString in fixed:
            rigid = None
        path = owner.GetPath().pathString
        if path not in bodies:
            pose, frames[path] = _pose(pxr, owner)
            bodies[path] = {"name": path, **pose, "geoms": []}
            if rigid is not None:
                bodies[path]["mass"] = _mass(pxr, stage, rigid, cache)
        geom = _geom(pxr, prim, frames[path], cache, meshes)
        if geom is not None:
            bodies[path]["geoms"].append(geom)
    found = [body for body in bodies.values() if body["geoms"]]
    short = short_names(body["name"] for body in found if "mass" in body)
    for body in found:
        body["name"] = short.get(body["name"], body["name"])
    return found, meshes


def is_guide(pxr: Any, prim: Any) -> bool:
    """A guide that is no collider, such as a spawn point's volume: neither collides nor renders."""
    return pxr.UsdGeom.Imageable(
        prim
    ).ComputePurpose() == pxr.UsdGeom.Tokens.guide and not prim.HasAPI(pxr.UsdPhysics.CollisionAPI)


def _owned(path: str, owners: Sequence[str]) -> bool:
    return any(f"/{owner}/" in path or path.startswith(f"{owner}/") for owner in owners)


def _fixed_to_world(pxr: Any, stage: Any, owners: Sequence[str]) -> set[str]:
    """The bodies a fixed joint holds to the world (no body0, or one in no rigid body); a joint between scene bodies is refused."""
    fixed = set()
    for prim in stage.Traverse():
        if not prim.IsA(pxr.UsdPhysics.Joint) or _owned(prim.GetPath().pathString, owners):
            continue
        joint = pxr.UsdPhysics.Joint(prim)
        held = [str(path) for path in joint.GetBody1Rel().GetTargets()]
        holders = [stage.GetPrimAtPath(path) for path in joint.GetBody0Rel().GetTargets()]
        to_world = not any(holder and rigid_body(pxr, holder) is not None for holder in holders)
        if prim.IsA(pxr.UsdPhysics.FixedJoint) and to_world:
            fixed.update(held)
        elif not all(_owned(path, owners) for path in held):
            raise ValueError(
                f"{prim.GetPath()} joins {held} to {[str(h.GetPath()) for h in holders]}: the dimsim "
                f"world has only free bodies and bodies fixed to the world, no joint between bodies"
            )
    return fixed


def rigid_body(pxr: Any, prim: Any) -> Any:
    """The rigid body a prim moves with: itself or its nearest ancestor with RigidBodyAPI, else None."""
    while prim and not prim.IsPseudoRoot():
        if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            return prim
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
        half = float(pxr.UsdGeom.Cube(prim).GetSizeAttr().Get()) / 2
        return {"type": "box", "size": [half * sx, half * sy, half * sz]}
    if prim.IsA(pxr.UsdGeom.Sphere):
        radius = float(pxr.UsdGeom.Sphere(prim).GetRadiusAttr().Get())
        return {"type": "sphere", "size": [radius * max(scale)]}
    for schema, kind in ((pxr.UsdGeom.Capsule, "capsule"), (pxr.UsdGeom.Cylinder, "cylinder")):
        if not prim.IsA(schema):
            continue
        shaped = schema(prim)
        if str(shaped.GetAxisAttr().Get()) != "Z":
            return None
        radius = float(shaped.GetRadiusAttr().Get()) * max(sx, sy)
        half = float(shaped.GetHeightAttr().Get()) / 2 * sz
        return {"type": kind, "size": [radius, half]}
    if prim.IsA(pxr.UsdGeom.Plane):
        plane = pxr.UsdGeom.Plane(prim)
        if str(plane.GetAxisAttr().Get()) != "Z":
            return None
        width = float(plane.GetWidthAttr().Get()) / 2 * sx
        length = float(plane.GetLengthAttr().Get()) / 2 * sy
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
    scaled = (points.reshape(-1, 3) * np.asarray(scale, dtype="<f4")).astype("<f4")
    return {
        "vertices": _b64(scaled),
        "faces": _b64(np.asarray(triangles, dtype="<u4")),
    }


def _mass(pxr: Any, stage: Any, prim: Any, cache: Any) -> float:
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
    meters = pxr.UsdGeom.GetStageMetersPerUnit(stage)
    volume = float(np.prod([max(float(side), 0.0) * meters for side in size]))
    return (density if density > 0 else _USD_PHYSICS_DEFAULT_DENSITY) * volume


def _xyzw(quat: Any) -> list[float]:
    imaginary = quat.GetImaginary()
    return [float(imaginary[0]), float(imaginary[1]), float(imaginary[2]), float(quat.GetReal())]


def _b64(array: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(array).tobytes()).decode()
