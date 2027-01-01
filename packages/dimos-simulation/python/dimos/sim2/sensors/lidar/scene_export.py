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

"""A ray scene's geoms as JSON, for the sim2_lidar NativeModule, which has no USD or MuJoCo of its own and casts the same triangles, planes and rounded geoms through dimos-sim2-ray-scene directly."""

from collections.abc import Collection
from dataclasses import dataclass
import json
from pathlib import Path
import time
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import XYZW_FROM_WXYZ
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.sensors.lidar.constants import SPACE_DIMENSIONS, TRIANGLE_CORNERS
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_BOX_CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
_BOX_FACES = np.array(
    [
        [0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
        [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5],
    ]
)  # fmt: skip
# What a taken mesh is left: a centimetre tetrahedron (vertices, faces), which compiles in no time.
_TETRAHEDRON = ([0, 0, 0, 0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01], [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3])
_PLANE = int(mujoco.mjtGeom.mjGEOM_PLANE)
_HFIELD = int(mujoco.mjtGeom.mjGEOM_HFIELD)
_TRIANGULATED = (int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_MESH))
_CASTABLE = frozenset(
    {
        int(mujoco.mjtGeom.mjGEOM_PLANE),
        int(mujoco.mjtGeom.mjGEOM_SPHERE),
        int(mujoco.mjtGeom.mjGEOM_CAPSULE),
        int(mujoco.mjtGeom.mjGEOM_ELLIPSOID),
        int(mujoco.mjtGeom.mjGEOM_CYLINDER),
        *_TRIANGULATED,
    }
)


class UncastableSceneError(ValueError):
    """A scene with geoms the native lidar's ray scene cannot cast (a heightfield on a moving body, say)."""


# float32 vertices and uint32 faces, as the native scenes take them (Open3D's RaycastingScene took them so).
Triangles = tuple[NDArray[np.float32], NDArray[np.uint32]]


@dataclass(frozen=True)
class SceneGeoms:
    """Which geoms the native lidar's ray scene casts, grouped as its scene cache holds them."""

    fixed_vertices: NDArray[np.float32]
    fixed_faces: NDArray[np.uint32]
    # Mujoco body ids with moving triangles, sorted; body_meshes[i] is bodies[i]'s, in its own frame.
    bodies: NDArray[np.int64]
    body_meshes: list[Triangles]
    planes: NDArray[np.int64]
    rounded: NDArray[np.int64]


def scene_geoms(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    groups: Collection[int],
    blind_to: Collection[int] = (),
    world_triangles: Triangles | None = None,
) -> SceneGeoms:
    """Which of `model`'s geoms in `groups` a ray scene casts (plus `world_triangles`, never compiled into it), without the bodies in `blind_to`, posed from `data`."""
    all_seen = [geom for geom in range(model.ngeom) if _seen(model, geom, groups, blind_to)]
    hfields = [geom for geom in all_seen if int(model.geom_type[geom]) == _HFIELD]
    moving_hfields = [geom for geom in hfields if model.body_weldid[model.geom_bodyid[geom]] != 0]
    if moving_hfields:
        raise UncastableSceneError("a ray scene cannot cast a heightfield on a moving body")
    # A static heightfield is triangulated into the fixed mesh below; everything else dispatches by type as before.
    seen = [geom for geom in all_seen if geom not in hfields]
    unsupported = {int(model.geom_type[geom]) for geom in seen} - _CASTABLE
    if unsupported:
        names = sorted(mujoco.mjtGeom(kind).name for kind in unsupported)
        raise UncastableSceneError(f"a ray scene cannot cast against {names} geoms")
    moves = {geom: bool(model.body_weldid[model.geom_bodyid[geom]] != 0) for geom in seen}
    kind = {geom: int(model.geom_type[geom]) for geom in seen}
    static = [geom for geom in seen if kind[geom] in _TRIANGULATED and not moves[geom]]
    fixed_vertices, fixed_faces = _joined(
        [
            *([world_triangles] if world_triangles else []),
            _triangles(model, data, static, model.body("world").id),
            *(_hfield_triangles(model, data, geom) for geom in hfields),
        ]
    )
    by_body: dict[int, list[int]] = {}
    for geom in seen:
        if kind[geom] in _TRIANGULATED and moves[geom]:
            by_body.setdefault(int(model.geom_bodyid[geom]), []).append(geom)
    bodies = np.array(sorted(by_body), dtype=np.int64)
    meshes = [_triangles(model, data, by_body[body], body) for body in bodies]
    planes = np.array([geom for geom in seen if kind[geom] == _PLANE], dtype=np.int64)
    rounded = np.array(
        [geom for geom in seen if kind[geom] not in _TRIANGULATED and kind[geom] != _PLANE],
        dtype=np.int64,
    )
    return SceneGeoms(fixed_vertices, fixed_faces, bodies, meshes, planes, rounded)


def _hfield_triangles(model: mujoco.MjModel, data: mujoco.MjData, geom: int) -> Triangles:
    """A heightfield's top surface only (never its base or sides, which a ground-scanning lidar never reaches), triangulated in world coordinates."""
    hfield = model.geom_dataid[geom]
    nrow, ncol = int(model.hfield_nrow[hfield]), int(model.hfield_ncol[hfield])
    x_radius, y_radius, elevation, _base_depth = model.hfield_size[hfield]
    adr = model.hfield_adr[hfield]
    heights = model.hfield_data[adr : adr + nrow * ncol].reshape(nrow, ncol) * elevation
    grid_x, grid_y = np.meshgrid(
        np.linspace(-x_radius, x_radius, ncol), np.linspace(-y_radius, y_radius, nrow)
    )
    local = np.stack([grid_x, grid_y, heights], axis=-1).reshape(-1, SPACE_DIMENSIONS)
    rotation = data.geom_xmat[geom].reshape(SPACE_DIMENSIONS, SPACE_DIMENSIONS)
    vertices = (local @ rotation.T + data.geom_xpos[geom]).astype(np.float32)
    cell_row, cell_col = np.meshgrid(np.arange(nrow - 1), np.arange(ncol - 1), indexing="ij")
    top_left = cell_row * ncol + cell_col
    faces = np.concatenate(
        [
            np.stack([top_left, top_left + ncol, top_left + 1], axis=-1),
            np.stack([top_left + 1, top_left + ncol, top_left + ncol + 1], axis=-1),
        ]
    ).reshape(-1, TRIANGLE_CORNERS)
    return vertices, faces.astype(np.uint32)


def _seen(
    model: mujoco.MjModel, geom: int, groups: Collection[int], blind_to: Collection[int]
) -> bool:
    """Whether a cast over `groups` hits geom geom: mj_ray skips a fully transparent geom too."""
    material = model.geom_matid[geom]
    alpha = model.mat_rgba[material, 3] if material >= 0 else model.geom_rgba[geom, 3]
    return (
        int(model.geom_group[geom]) in groups
        and int(model.geom_bodyid[geom]) not in blind_to
        and alpha > 0
    )


def _matrices(quaternions: NDArray[np.float64]) -> NDArray[np.float64]:
    """Each (x, y, z, w) quaternion's rotation matrix, normalised first as MuJoCo's kinematics normalises a mocap body's."""
    if not len(quaternions):
        return np.zeros((0, 3, 3))
    return np.asarray(Rotation.from_quat(quaternions).as_matrix())


def _mesh(model: mujoco.MjModel, geom: int) -> tuple[NDArray[np.floating], NDArray[np.integer]]:
    """A geom's triangles in its own frame: a box's from its half sizes, a mesh's as compiled (views of the model's arrays)."""
    if model.geom_type[geom] == int(mujoco.mjtGeom.mjGEOM_BOX):
        return _BOX_CORNERS * model.geom_size[geom], _BOX_FACES
    mesh = model.geom_dataid[geom]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    face_start, face_count = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
    return (
        model.mesh_vert[start : start + count],
        model.mesh_face[face_start : face_start + face_count],
    )


def _triangles(
    model: mujoco.MjModel, data: mujoco.MjData, geoms: list[int], body: int
) -> Triangles:
    """The geoms' triangles, as posed in `data`, in `body`'s frame (the world's for the world body), each geom's posed in float64 first."""
    meshes = [_mesh(model, geom) for geom in geoms]
    vertex_count = sum(len(points) for points, _ in meshes)
    vertices = np.empty((vertex_count, SPACE_DIMENSIONS), dtype=np.float32)
    face_count = sum(len(triangles) for _, triangles in meshes)
    faces = np.empty((face_count, TRIANGLE_CORNERS), dtype=np.uint32)
    rotation = data.xmat[body].reshape(SPACE_DIMENSIONS, SPACE_DIMENSIONS)
    position = data.xpos[body]
    vertex, face = 0, 0
    for geom, (local, triangles) in zip(geoms, meshes, strict=True):
        world = (
            np.asarray(local, dtype=np.float64)
            @ data.geom_xmat[geom].reshape(SPACE_DIMENSIONS, SPACE_DIMENSIONS).T
            + data.geom_xpos[geom]
        )
        vertices[vertex : vertex + len(local)] = (world - position) @ rotation
        faces[face : face + len(triangles)] = triangles + vertex
        vertex, face = vertex + len(local), face + len(triangles)
    return vertices, faces


def _joined(parts: list[Triangles]) -> Triangles:
    """Triangle sets as one, each one's faces moved past the vertices before it."""
    parts = [part for part in parts if len(part[1])]
    if not parts:
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.uint32)
    if len(parts) == 1:
        return parts[0]
    vertices = np.concatenate([points for points, _ in parts])
    starts = np.cumsum([0, *(len(points) for points, _ in parts[:-1])])
    faces = np.concatenate(
        [triangles + np.uint32(start) for (_, triangles), start in zip(parts, starts, strict=True)]
    )
    return vertices, faces


def take_world_meshes(spec: mujoco.MjSpec, cast_group: int = SCENE_VISUAL_GROUP) -> Triangles:
    """The triangles a lidar sees of the world body's mesh geoms (each placed by its own offset and its mesh's scale, in no frame and with no reference pose, one geom per mesh), taken out of `spec` before MuJoCo compiles it: a compiled mesh's BVH, normals and polygons were most of a large scene's memory, and a ray scene casts none of them. A geom is seen as the native lidar sees one: in `cast_group` (the scene's visible group, SCENE_VISUAL_GROUP, by default), and not fully transparent. Each taken mesh is left a hidden centimetre tetrahedron, since deleting from a spec copies the whole model."""
    # Where a taken mesh's leftover tetrahedron hides: any group but cast_group, so it is never cast again.
    hidden_group = COLLISION_GROUP if cast_group != COLLISION_GROUP else SCENE_VISUAL_GROUP
    users: dict[str, int] = {}
    for geom in spec.geoms:
        if geom.type == mujoco.mjtGeom.mjGEOM_MESH:
            users[geom.meshname] = users.get(geom.meshname, 0) + 1
    taken: list[Triangles] = []
    for geom in spec.worldbody.geoms:
        if geom.type != mujoco.mjtGeom.mjGEOM_MESH or users[geom.meshname] != 1 or geom.frame:
            continue
        mesh = spec.mesh(geom.meshname)
        if (
            mesh is None
            or mesh.file
            or not len(mesh.userface)
            or np.any(mesh.refpos != 0)
            or np.any(mesh.refquat != [1, 0, 0, 0])
        ):
            continue
        material = spec.material(geom.material) if geom.material else None
        alpha = material.rgba[3] if material is not None else geom.rgba[3]
        if geom.group == cast_group and alpha > 0:
            vertices = np.asarray(mesh.uservert, dtype=np.float32).reshape(-1, SPACE_DIMENSIONS)
            if (
                np.any(geom.pos != 0)
                or np.any(geom.quat != [1, 0, 0, 0])
                or np.any(mesh.scale != 1)
            ):
                # As MuJoCo places a mesh: scaled, then turned and moved by its geom (posed in float64, as compiled triangles are).
                rotation = Rotation.from_quat(geom.quat, scalar_first=True).as_matrix()
                placed = (vertices * mesh.scale) @ rotation.T + geom.pos
                vertices = placed.astype(np.float32)
            faces = np.asarray(mesh.userface, dtype=np.uint32).reshape(-1, TRIANGLE_CORNERS)
            taken.append((vertices, faces))
        mesh.uservert, mesh.userface = _TETRAHEDRON
        mesh.usernormal, mesh.usertexcoord, mesh.userfacenormal, mesh.userfacetexcoord = (
            [],
            [],
            [],
            [],
        )
        # contype/conaffinity 0: physics must not collide the leftover tetrahedron with anything.
        geom.group, geom.contype, geom.conaffinity = hidden_group, 0, 0
    return _joined(taken)


def scene_cache_path(scene: UsdModel, excluded_bodies: tuple[str, ...], cast_group: int) -> Path:
    """Where export_scene_cache writes this (scene, excluded_bodies, cast_group)'s geoms."""
    from dimos.utils.data import get_generated_data_dir  # local: avoids a cycle at import time

    key = "-".join([str(scene_revision(scene)), *sorted(excluded_bodies), str(cast_group)])
    return get_generated_data_dir(f"sim2/lidar_scene_cache/{key}.json")


def export_scene_cache(
    scene: UsdModel,
    excluded_bodies: tuple[str, ...] = (),
    *,
    cast_group: int = SCENE_VISUAL_GROUP,
    output: Path | None = None,
) -> Path:
    """Write this scene's cast geoms as JSON (the sim2_lidar NativeModule's scene_cache config field); A keyed path (``output`` unset) that already exists is reused rather than rebuilt, as the .mjb model cache does."""
    path = output or scene_cache_path(scene, excluded_bodies, cast_group)
    if output is None and path.exists():
        logger.info("scene cache hit", path=str(path))
        return path
    started = time.perf_counter()
    spec = build_optical_scene(scene, cast_group=cast_group)
    world_triangles = take_world_meshes(spec, cast_group)
    geometry = MujocoGeometry(spec.compile(), scene_revision(scene))
    geometry.select_surfaces(excluded_bodies)
    model, data = geometry.model, geometry.data
    # The static triangles are taken where the data puts them: the scene's bodies at their authored poses.
    mujoco.mj_kinematics(model, data)
    blind = {model.body(name).id for name in excluded_bodies}
    geoms = scene_geoms(
        model, data, groups=(cast_group,), blind_to=blind, world_triangles=world_triangles
    )

    def body_name(mujoco_body_id: int) -> str:
        return str(geometry.body_ids[mujoco_body_id - 1])

    bodies = [
        {
            "body_path": body_name(body),
            "vertices": vertices.astype(np.float32).tolist(),
            "faces": faces.astype(np.uint32).tolist(),
            "radius": float(np.linalg.norm(vertices, axis=1).max()) if len(vertices) else 0.0,
        }
        for body, (vertices, faces) in zip(geoms.bodies, geoms.body_meshes, strict=True)
    ]

    shapes = np.concatenate([geoms.planes, geoms.rounded]).astype(np.int64)
    shape_bodies = model.geom_bodyid[shapes]
    # 0 (the world body's id) marks a shape that never moves, as no real body is id 0.
    moving_body = np.where(model.body_weldid[shape_bodies] != 0, shape_bodies, 0)
    # A moving shape's offset is body-local (geom_pos/geom_quat); a static one's is the world pose mj_kinematics put it at.
    local_pos = model.geom_pos[shapes]
    local_mat = _matrices(model.geom_quat[shapes][:, XYZW_FROM_WXYZ])
    world_pos = data.geom_xpos[shapes]
    world_mat = data.geom_xmat[shapes].reshape(-1, SPACE_DIMENSIONS, SPACE_DIMENSIONS)

    def shape_entry(row: int, geom: int) -> dict[str, Any]:
        moving = bool(moving_body[row])
        pos = local_pos[row] if moving else world_pos[row]
        mat = local_mat[row] if moving else world_mat[row]
        return {
            "body_path": body_name(int(moving_body[row])) if moving else None,
            "local_pos": pos.tolist(),
            "local_mat": mat.reshape(-1).tolist(),
        }

    planes = [
        {**shape_entry(row, geom), "half_size": model.geom_size[geom].tolist()}
        for row, geom in enumerate(geoms.planes)
    ]
    rounded = [
        {
            **shape_entry(len(geoms.planes) + row, geom),
            "kind": int(model.geom_type[geom]),
            "size": model.geom_size[geom].tolist(),
            "radius": float(model.geom_rbound[geom]),
        }
        for row, geom in enumerate(geoms.rounded)
    ]

    cache = {
        "scene_revision": geometry.revision,
        "excluded_bodies": list(excluded_bodies),
        "fixed_vertices": geoms.fixed_vertices.astype(np.float32).tolist(),
        "fixed_faces": geoms.fixed_faces.astype(np.uint32).tolist(),
        "bodies": bodies,
        "planes": planes,
        "rounded": rounded,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(cache))
    logger.info(
        "scene cache built", path=str(path), seconds=round(time.perf_counter() - started, 2)
    )
    return path
