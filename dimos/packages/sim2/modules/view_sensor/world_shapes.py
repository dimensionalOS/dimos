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

"""What a lidar casts against: the compiled world's bodies, joints, sites and shapes in one file (an 8-byte header length, a JSON header naming each array's dtype, shape and offset, then the arrays' little-endian bytes), which a native sensor reads (sim2_livox's shapes.rs) to pose and cast the world without a MuJoCo of its own. A geom's alpha is its prim's opacity read from the USD here (usd_opacity), never from MuJoCo's materials, which the physics world drops."""

from collections.abc import Mapping
import json
from pathlib import Path
import struct
import tempfile
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.modules.view_sensor.world import USD_SUFFIXES

# The key the world announces this file's path under, on its world entity.
SHAPES = "shapes"
# What a merged visual mesh (merge_visuals) and its geom are named, then a number.
SEEN = "sim2:seen:"

_BOX_CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
_BOX_FACES = np.array(
    [
        [0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
        [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5],
    ]
)  # fmt: skip

_DTYPES = {np.dtype("<f8"): "f64", np.dtype("<f4"): "f32", np.dtype("<i4"): "i32"}


def usd_opacity(scene: Path) -> dict[str, float]:
    """Each geometry prim's opacity as a lidar sees it, by prim path (which MuJoCo names a geom by), only where it is not 1: its bound UsdPreviewSurface's opacity, else its displayOpacity."""
    if scene.suffix.lower() not in USD_SUFFIXES:
        return {}
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    from pxr import UsdShade

    UsdGeom = pxr.UsdGeom
    stage = pxr.Usd.Stage.Open(str(scene))
    prims = [
        prim
        for prim in stage.Traverse(pxr.Usd.TraverseInstanceProxies())
        if prim.IsA(UsdGeom.Gprim)
    ]
    materials, _ = UsdShade.MaterialBindingAPI.ComputeBoundMaterials(prims)
    surfaces: dict[str, float | None] = {}
    opacity: dict[str, float] = {}
    for prim, material in zip(prims, materials, strict=True):
        value = None
        if material:
            key = str(material.GetPath())
            if key not in surfaces:
                surfaces[key] = _surface_opacity(UsdShade, material)
            value = surfaces[key]
        if value is None:
            shown = UsdGeom.Gprim(prim).GetDisplayOpacityPrimvar()
            values = shown.Get() if shown and shown.HasAuthoredValue() else None
            value = float(values[0]) if values is not None and len(values) else None
        if value is not None and value != 1.0:
            opacity[str(prim.GetPath())] = value
    return opacity


def _surface_opacity(UsdShade: Any, material: Any) -> float | None:
    """A material's UsdPreviewSurface opacity when it is a value (None: no preview surface, or one a texture sets)."""
    shader, _, _ = material.ComputeSurfaceSource()
    if not shader or shader.GetIdAttr().Get() != "UsdPreviewSurface":
        return None
    given = shader.GetInput("opacity")
    if not given:
        return 1.0
    for attribute in given.GetValueProducingAttributes():
        if UsdShade.Input.IsInput(attribute):
            value = attribute.Get()
            return 1.0 if value is None else float(value)
    return None


def opacity_of(name: str, opacity: Mapping[str, float]) -> float:
    """A geom's opacity: its prim's, else its nearest ancestor prim's (a geom MuJoCo split off its prim), else 1."""
    path = name
    while path:
        if path in opacity:
            return opacity[path]
        path = path.rpartition("/")[0]
    return 1.0


def _geom_triangles(
    geom: Any, meshes: Mapping[str, Any]
) -> tuple[NDArray[np.float64], NDArray[np.int64]] | None:
    """A box or mesh geom's triangles in its body's frame; None for any other, or one whose frame or vertices a spec does not hold plainly."""
    if geom.frame is not None or geom.alt.type != mujoco.mjtOrientation.mjORIENTATION_QUAT:
        return None
    if geom.type == mujoco.mjtGeom.mjGEOM_BOX:
        local, faces = _BOX_CORNERS * np.asarray(geom.size, float), _BOX_FACES
    elif geom.type == mujoco.mjtGeom.mjGEOM_MESH and geom.meshname in meshes:
        mesh = meshes[geom.meshname]
        if not len(mesh.uservert) or not len(mesh.userface) or mesh.file:
            return None
        local = np.asarray(mesh.uservert, float).reshape(-1, 3) * np.asarray(mesh.scale, float)
        faces = np.asarray(mesh.userface, np.int64).reshape(-1, 3)
    else:
        return None
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, np.asarray(geom.quat, float))
    return local @ rotation.reshape(3, 3).T + np.asarray(geom.pos, float), faces


def merge_visuals(spec: mujoco.MjSpec, opacity: Mapping[str, float]) -> None:
    """Replace each body's purely visual box and mesh geoms (touching nothing) by one mesh per geom group and opacity (the geom's alpha), so a model of many small parts casts as few; the rest keep their own."""
    meshes = {mesh.name: mesh for mesh in spec.meshes}
    merged: dict[
        tuple[int, int, float], tuple[Any, list[tuple[NDArray[np.float64], NDArray[np.int64]]]]
    ] = {}
    gone: list[Any] = []
    for geom in spec.geoms:
        if geom.contype or geom.conaffinity:
            continue
        alpha = opacity_of(geom.name, opacity)
        triangles = _geom_triangles(geom, meshes)
        if triangles is None:
            geom.rgba = [*geom.rgba[:3], alpha]
            continue
        body = geom.parent
        merged.setdefault((body.id, int(geom.group), alpha), (body, []))[1].append(triangles)
        gone.append(geom)
    used = {geom.meshname for geom in gone}
    for geom in gone:
        spec.delete(geom)
    kept = {geom.meshname for geom in spec.geoms}
    for name in used - kept:
        spec.delete(meshes[name])
    for index, ((_, group, alpha), (body, pieces)) in enumerate(merged.items()):
        vertices, faces, offset = [], [], 0
        for local, triangles in pieces:
            vertices.append(local)
            faces.append(triangles + offset)
            offset += len(local)
        mesh = spec.add_mesh(name=f"{SEEN}{index}")
        mesh.uservert = np.concatenate(vertices).ravel().tolist()
        mesh.userface = np.concatenate(faces).ravel().tolist()
        # A visual surface need not close, so it weighs as a shell.
        mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        body.add_geom(
            name=f"{SEEN}{index}",
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mesh.name,
            contype=0,
            conaffinity=0,
            group=group,
            rgba=[0.5, 0.5, 0.5, alpha],
        )


def set_opacity(model: mujoco.MjModel, opacity: Mapping[str, float]) -> None:
    """Each geom's alpha its USD opacity, as rays read it; a merged visual (merge_visuals) has its own already."""
    for geom in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom) or ""
        if not name.startswith(SEEN):
            model.geom_rgba[geom, 3] = opacity_of(name, opacity)


def _arrays(model: mujoco.MjModel) -> dict[str, NDArray[np.generic]]:
    f64, i32 = "<f8", "<i4"
    return {
        "gravity": model.opt.gravity.astype(f64),
        "qpos0": model.qpos0.astype(f64),
        "body_parent": model.body_parentid.astype(i32),
        "body_pos": model.body_pos.astype(f64),
        "body_quat": model.body_quat.astype(f64),
        "body_mocap": model.body_mocapid.astype(i32),
        "body_jntadr": model.body_jntadr.astype(i32),
        "body_jntnum": model.body_jntnum.astype(i32),
        "body_weld": model.body_weldid.astype(i32),
        "body_geomnum": model.body_geomnum.astype(i32),
        "jnt_type": model.jnt_type.astype(i32),
        "jnt_qposadr": model.jnt_qposadr.astype(i32),
        "jnt_pos": model.jnt_pos.astype(f64),
        "jnt_axis": model.jnt_axis.astype(f64),
        "site_body": model.site_bodyid.astype(i32),
        "site_pos": model.site_pos.astype(f64),
        "site_quat": model.site_quat.astype(f64),
        "geom_body": model.geom_bodyid.astype(i32),
        "geom_type": model.geom_type.astype(i32),
        "geom_group": model.geom_group.astype(i32),
        "geom_alpha": model.geom_rgba[:, 3].astype("<f4"),
        "geom_size": model.geom_size.astype(f64),
        "geom_rbound": model.geom_rbound.astype(f64),
        "geom_pos": model.geom_pos.astype(f64),
        "geom_quat": model.geom_quat.astype(f64),
        "geom_mesh": model.geom_dataid.astype(i32),
        "mesh_vertadr": model.mesh_vertadr.astype(i32),
        "mesh_vertnum": model.mesh_vertnum.astype(i32),
        "mesh_faceadr": model.mesh_faceadr.astype(i32),
        "mesh_facenum": model.mesh_facenum.astype(i32),
        "mesh_vert": model.mesh_vert.astype("<f4"),
        "mesh_face": model.mesh_face.astype(i32),
    }


def write_world_shapes(model: mujoco.MjModel, path: Path) -> None:
    """Write ``model``'s shapes to ``path`` so a reader sees all of it or none."""
    named = {
        "body": (mujoco.mjtObj.mjOBJ_BODY, model.nbody),
        "joint": (mujoco.mjtObj.mjOBJ_JOINT, model.njnt),
        "site": (mujoco.mjtObj.mjOBJ_SITE, model.nsite),
    }
    names = {
        kind: [mujoco.mj_id2name(model, obj, index) or "" for index in range(count)]
        for kind, (obj, count) in named.items()
    }
    layout: dict[str, dict[str, object]] = {}
    offset, blobs = 0, []
    for name, array in _arrays(model).items():
        contiguous = np.ascontiguousarray(array)
        layout[name] = {
            "dtype": _DTYPES[contiguous.dtype],
            "shape": list(contiguous.shape),
            "offset": offset,
        }
        blobs.append(contiguous.tobytes())
        offset += contiguous.nbytes
    header = {"names": names, "arrays": layout}
    encoded = json.dumps(header).encode()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, prefix=f"{path.name}.", suffix=".partial", delete=False
    ) as partial:
        partial.write(struct.pack("<Q", len(encoded)))
        partial.write(encoded)
        for blob in blobs:
            partial.write(blob)
    Path(partial.name).replace(path)
