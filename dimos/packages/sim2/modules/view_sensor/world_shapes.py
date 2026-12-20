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

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import json
from pathlib import Path
import struct
import tempfile
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.modules.view_sensor.world import USD_SUFFIXES, spec_bodies, spec_geoms
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# The key the world announces this file's path under, on its world entity.
SHAPES = "shapes"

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


@dataclass
class Visual:
    """A purely visual geom (touching nothing) as rays see it, in the frame of the body it was authored on: a box or mesh as triangles, else MuJoCo's primitive."""

    body: str
    group: int
    alpha: float
    vertices: NDArray[np.float64] | None = None
    faces: NDArray[np.int64] | None = None
    kind: int = int(mujoco.mjtGeom.mjGEOM_MESH)
    size: tuple[float, float, float] = (0.0, 0.0, 0.0)
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


# Each body's parent and its pose in it, by name, as authored (before fusing moves anything).
Chain = dict[str, tuple[str, NDArray[np.float64], NDArray[np.float64]] | None]

_PRIMITIVES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE),
    int(mujoco.mjtGeom.mjGEOM_SPHERE),
    int(mujoco.mjtGeom.mjGEOM_CAPSULE),
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID),
    int(mujoco.mjtGeom.mjGEOM_CYLINDER),
}
# A valid stand-in for a visual mesh's data, which physics discards (discardvisual) but compiles first.
_TETRA = [0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]


def _plain(element: Any) -> bool:
    """Whether an element's pose is a plain position and quaternion in its body (no frame, no alternative orientation)."""
    return element.frame is None and element.alt.type == mujoco.mjtOrientation.mjORIENTATION_QUAT


def take_visuals(
    spec: mujoco.MjSpec, opacity: Mapping[str, float], geoms: list[Any] | None = None
) -> tuple[list[Visual], Chain]:
    """Each purely visual geom's shape and its USD opacity, and each body's pose in its parent; each visual mesh's data is then a stand-in, so physics (which discards them) compiles without processing it."""
    meshes = {mesh.name: mesh for mesh in spec.meshes}
    visuals: list[Visual] = []
    shown_meshes: set[str] = set()
    colliding_meshes: set[str] = set()
    for geom in spec_geoms(spec) if geoms is None else geoms:
        if geom.contype or geom.conaffinity:
            colliding_meshes.add(geom.meshname)
            continue
        name = geom.name or geom.meshname
        if not _plain(geom):
            raise ValueError(f"{name}: a visual geom needs a plain position and quaternion")
        body, group, alpha = geom.parent.name, int(geom.group), opacity_of(geom.name, opacity)
        kind = int(geom.type)
        if kind == int(mujoco.mjtGeom.mjGEOM_BOX):
            local, faces = _BOX_CORNERS * np.asarray(geom.size, float), _BOX_FACES
        elif kind == int(mujoco.mjtGeom.mjGEOM_MESH) and geom.meshname in meshes:
            mesh = meshes[geom.meshname]
            shown_meshes.add(mesh.name)
            vertices = np.asarray(mesh.uservert, float).reshape(-1, 3)
            faces = np.asarray(mesh.userface, np.int64).reshape(-1, 3)
            if mesh.file or not len(faces):
                logger.warning(
                    f"sim2: rays will not see {name}, a visual mesh with no triangles of its own"
                )
                continue
            if len(vertices) < 4 or _area(vertices, faces) <= 1e-12:
                continue
            local = vertices * np.asarray(mesh.scale, float)
        elif kind in _PRIMITIVES:
            visuals.append(
                Visual(
                    body, group, alpha, kind=kind, size=tuple(geom.size),
                    pos=tuple(geom.pos), quat=tuple(geom.quat),
                )
            )  # fmt: skip
            continue
        else:
            logger.warning(f"sim2: rays will not see {name}, a visual {mujoco.mjtGeom(kind).name}")
            continue
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, np.asarray(geom.quat, float))
        placed = local @ rotation.reshape(3, 3).T + np.asarray(geom.pos, float)
        visuals.append(Visual(body, group, alpha, placed, faces))
    for name in shown_meshes - colliding_meshes:
        # The stand-in has none of the mesh's normals or texture coordinates: kept, they no longer match its vertices ("texcoord must be 2*nv") when a compile does process it.
        stand_in = meshes[name]
        stand_in.uservert, stand_in.userface = _TETRA, []
        stand_in.usernormal, stand_in.userfacenormal = [], []
        stand_in.usertexcoord, stand_in.userfacetexcoord = [], []
    chain: Chain = {}
    for body in spec_bodies(spec):
        if body.parent is None or body.name == spec.worldbody.name:
            continue
        chain[body.name] = (
            (body.parent.name, np.asarray(body.pos, float), np.asarray(body.quat, float))
            if _plain(body)
            else None
        )
    return visuals, chain


def _area(vertices: NDArray[np.float64], faces: NDArray[np.int64]) -> float:
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    return float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)


def _in_kept_body(
    body: str, kept: Mapping[str, int], chain: Chain
) -> tuple[int, NDArray[np.float64], NDArray[np.float64]]:
    """The kept body ``body`` was fused into (itself if kept), and ``body``'s pose in it."""
    pos, quat = np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    while body not in kept:
        link = chain.get(body)
        if link is None:
            raise ValueError(f"{body}: a body fused away whose pose in its parent is not plain")
        parent, offset, turn = link
        moved = np.zeros(3)
        mujoco.mju_rotVecQuat(moved, pos, turn)
        composed = np.zeros(4)
        mujoco.mju_mulQuat(composed, turn, quat)
        pos, quat, body = moved + offset, composed, parent
    return kept[body], pos, quat


def _rbound(kind: int, size: NDArray[np.float64]) -> float:
    """MuJoCo's bounding radius of a primitive about its center."""
    if kind == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        return float(size[0])
    if kind == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
        return float(size[0] + size[1])
    if kind == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
        return float(np.hypot(size[0], size[1]))
    if kind == int(mujoco.mjtGeom.mjGEOM_ELLIPSOID):
        return float(np.max(size))
    return 0.0


def _arrays(
    model: mujoco.MjModel,
    opacity: Mapping[str, float],
    visuals: Sequence[Visual],
    chain: Chain,
) -> dict[str, NDArray[np.generic]]:
    f64, i32 = "<f8", "<i4"
    geom_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(model.ngeom)
    ]
    geoms: dict[str, list[Any]] = {
        "geom_body": list(model.geom_bodyid),
        "geom_type": list(model.geom_type),
        "geom_group": list(model.geom_group),
        "geom_alpha": [opacity_of(name, opacity) for name in geom_names],
        "geom_size": list(model.geom_size),
        "geom_rbound": list(model.geom_rbound),
        "geom_pos": list(model.geom_pos),
        "geom_quat": list(model.geom_quat),
        "geom_mesh": list(model.geom_dataid),
    }
    vertex_blocks, face_blocks = [model.mesh_vert.astype(np.float64)], [model.mesh_face]
    mesh_vertadr, mesh_vertnum = list(model.mesh_vertadr), list(model.mesh_vertnum)
    mesh_faceadr, mesh_facenum = list(model.mesh_faceadr), list(model.mesh_facenum)
    vertex_count, face_count = len(model.mesh_vert), len(model.mesh_face)
    body_geomnum = model.body_geomnum.astype(i32).copy()

    def add_geom(
        body: int,
        kind: int,
        group: int,
        alpha: float,
        size: Any,
        rbound: float,
        pos: Any,
        quat: Any,
        mesh: int,
    ) -> None:
        for key, value in zip(
            geoms, (body, kind, group, alpha, size, rbound, pos, quat, mesh), strict=True
        ):
            geoms[key].append(value)
        body_geomnum[body] += 1

    kept = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or "": b for b in range(model.nbody)
    }
    kept[mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, 0) or "world"] = 0
    merged: dict[tuple[int, int, float], list[NDArray[np.float64]]] = {}
    merged_faces: dict[tuple[int, int, float], list[NDArray[np.int64]]] = {}
    for visual in visuals:
        body, pos, quat = _in_kept_body(visual.body, kept, chain)
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, quat)
        rotation = rotation.reshape(3, 3)
        if visual.vertices is None:
            geom_pos, geom_quat = np.zeros(3), np.zeros(4)
            mujoco.mju_rotVecQuat(geom_pos, np.asarray(visual.pos, float), quat)
            mujoco.mju_mulQuat(geom_quat, quat, np.asarray(visual.quat, float))
            size = np.asarray(visual.size, float)
            add_geom(
                body,
                visual.kind,
                visual.group,
                visual.alpha,
                size,
                _rbound(visual.kind, size),
                geom_pos + pos,
                geom_quat,
                -1,
            )
            continue
        key = (body, visual.group, visual.alpha)
        merged.setdefault(key, []).append(visual.vertices @ rotation.T + pos)
        merged_faces.setdefault(key, []).append(visual.faces)
    # Each kept body's visuals as one mesh per geom group and opacity, so a model of many small parts casts as few.
    for (body, group, alpha), pieces in merged.items():
        offset, faces = 0, []
        for vertices, triangles in zip(pieces, merged_faces[(body, group, alpha)], strict=True):
            faces.append(triangles + offset)
            offset += len(vertices)
        vertices = np.concatenate(pieces)
        mesh = len(mesh_vertadr)
        mesh_vertadr.append(vertex_count)
        mesh_vertnum.append(len(vertices))
        mesh_faceadr.append(face_count)
        mesh_facenum.append(sum(len(f) for f in faces))
        vertex_count += len(vertices)
        face_count += mesh_facenum[-1]
        vertex_blocks.append(vertices)
        face_blocks.append(np.concatenate(faces))
        rbound = float(np.linalg.norm(vertices, axis=1).max())
        add_geom(
            body,
            int(mujoco.mjtGeom.mjGEOM_MESH),
            group,
            alpha,
            np.zeros(3),
            rbound,
            np.zeros(3),
            np.array([1.0, 0.0, 0.0, 0.0]),
            mesh,
        )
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
        "body_geomnum": body_geomnum,
        "jnt_type": model.jnt_type.astype(i32),
        "jnt_qposadr": model.jnt_qposadr.astype(i32),
        "jnt_pos": model.jnt_pos.astype(f64),
        "jnt_axis": model.jnt_axis.astype(f64),
        "site_body": model.site_bodyid.astype(i32),
        "site_pos": model.site_pos.astype(f64),
        "site_quat": model.site_quat.astype(f64),
        "geom_body": np.array(geoms["geom_body"], i32),
        "geom_type": np.array(geoms["geom_type"], i32),
        "geom_group": np.array(geoms["geom_group"], i32),
        "geom_alpha": np.array(geoms["geom_alpha"], "<f4"),
        "geom_size": np.array(geoms["geom_size"], f64).reshape(-1, 3),
        "geom_rbound": np.array(geoms["geom_rbound"], f64),
        "geom_pos": np.array(geoms["geom_pos"], f64).reshape(-1, 3),
        "geom_quat": np.array(geoms["geom_quat"], f64).reshape(-1, 4),
        "geom_mesh": np.array(geoms["geom_mesh"], i32),
        "mesh_vertadr": np.array(mesh_vertadr, i32),
        "mesh_vertnum": np.array(mesh_vertnum, i32),
        "mesh_faceadr": np.array(mesh_faceadr, i32),
        "mesh_facenum": np.array(mesh_facenum, i32),
        "mesh_vert": np.concatenate(vertex_blocks).astype("<f4").reshape(-1, 3),
        "mesh_face": np.concatenate(face_blocks).astype(i32).reshape(-1, 3),
    }


def write_world_shapes(
    model: mujoco.MjModel,
    path: Path,
    opacity: Mapping[str, float] = {},
    visuals: Sequence[Visual] = (),
    chain: Chain | None = None,
) -> None:
    """Write ``model``'s shapes, each geom's alpha its USD ``opacity``, with the ``visuals`` physics has none of (take_visuals) on the bodies they were fused into, to ``path`` so a reader sees all of it or none."""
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
    for name, array in _arrays(model, opacity, visuals, chain or {}).items():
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


def read_world_shapes(path: Path) -> tuple[dict[str, list[str]], dict[str, NDArray[np.generic]]]:
    """A shapes file's names (body, joint, site) and arrays, as write_world_shapes wrote them."""
    data = path.read_bytes()
    (length,) = struct.unpack("<Q", data[:8])
    header = json.loads(data[8 : 8 + length])
    blob = data[8 + length :]
    dtypes = {name: dtype for dtype, name in _DTYPES.items()}
    arrays = {}
    for name, spec in header["arrays"].items():
        count = int(np.prod(spec["shape"]))
        arrays[name] = np.frombuffer(blob, dtypes[spec["dtype"]], count, spec["offset"]).reshape(
            spec["shape"]
        )
    return header["names"], arrays
