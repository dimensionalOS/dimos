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

"""Sensor rays cast in Rust (the sim2_ray_scene extension, from jeff/feat/m20_sim2's sim2): static triangles in one Embree BVH, each moving body's in its own frame, and MuJoCo's planes and rounded geoms as mj_ray casts them (mj_multiRay over office 555's 4150 geoms costs ~60 ms a scan)."""

from collections.abc import Callable, Collection
import ctypes
from dataclasses import dataclass
import gc
import sys
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import UNIT_QUATERNION_TOLERANCE
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.sensors.lidar.constants import SPACE_DIMENSIONS, TRIANGLE_CORNERS
from dimos.sim2.sensors.lidar.raycasters.native import ray_scene_native
from dimos.sim2.state import ORIENTATION, body_names, body_rows
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP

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
    """A scene with geoms a ray scene cannot cast (a heightfield on a moving body, say), which MuJoCo's mj_ray can."""


Poses = tuple[NDArray[np.float64], ...]
# float32 vertices and uint32 faces, as the native scenes take them (Open3D's RaycastingScene took them so).
Triangles = tuple[NDArray[np.float32], NDArray[np.uint32]]


@dataclass(frozen=True)
class SceneGeoms:
    """Which geoms a ray scene casts, grouped as RayScene.__init__ (and a native scene exporter) need them."""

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
    local = np.stack([grid_x, grid_y, heights], axis=-1).reshape(-1, 3)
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


class RayScene:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        groups: Collection[int],
        blind_to: Collection[int] = (),
        native_scene: Callable[..., Any] | None = None,
        world_triangles: Triangles | None = None,
    ) -> None:
        """A cast of what `model`'s geoms in `groups` show (and `world_triangles`, static triangles in world coordinates that were never compiled into it), posed from `data`, without the bodies in `blind_to`, by `native_scene` (sim2_ray_scene.Scene's constructor, Embree's when None). It keeps no reference to `model` or `data`: set_poses poses what moves from body poses."""
        geoms = scene_geoms(model, data, groups, blind_to, world_triangles)
        self.native = (native_scene or ray_scene_native().Scene)(
            (geoms.fixed_vertices, geoms.fixed_faces),
            # Each body's triangles with the radius about its origin that holds them.
            [
                (vertices, faces, float(np.linalg.norm(vertices, axis=1).max()))
                for vertices, faces in geoms.body_meshes
            ],
            model.geom_size[geoms.planes],
            (
                [int(model.geom_type[geom]) for geom in geoms.rounded],
                model.geom_size[geoms.rounded],
                [float(model.geom_rbound[geom]) for geom in geoms.rounded],
            ),
        )
        bodies, planes, rounded = geoms.bodies, geoms.planes, geoms.rounded
        # Which bodies carry moving triangles, as rows of set_poses' bodies (every body but the world, in model order).
        self._body_rows = bodies - 1
        # Each plane and rounded geom on its body (its row, -1 on a body that does not move) at its offset there.
        shapes = np.concatenate([planes, rounded]).astype(np.int64)
        shape_bodies = model.geom_bodyid[shapes]
        self._shape_rows = np.where(model.body_weldid[shape_bodies] != 0, shape_bodies - 1, -1)
        self._shape_pos = model.geom_pos[shapes].copy()
        self._shape_mat = _matrices(model.geom_quat[shapes][:, [1, 2, 3, 0]])
        # Whether anything the rays see moves (a moving body's triangles, or a plane or rounded geom on one), so the GPU sweep can skip re-posing a still scene.
        self.moves = bool(len(bodies)) or bool(np.any(self._shape_rows >= 0))
        self._plane_count = len(planes)
        # Where the moving bodies, planes and rounded geoms are now (set_poses moves them), as a cast and the GPU sweep read them.
        self.poses: Poses = tuple(
            np.array(pose_array, dtype=np.float64)
            for pose_array in (
                data.xpos[bodies],
                data.xmat[bodies],
                data.geom_xpos[planes],
                data.geom_xmat[planes],
                data.geom_xpos[rounded],
                data.geom_xmat[rounded],
            )
        )

    def set_poses(self, rows: NDArray[np.float64]) -> None:
        """Pose what moves from each body's world pose (``rows``: x, y, z, qx, qy, qz, qw, every body but the world, in model order), as MuJoCo's kinematics poses mocap bodies and their geoms."""
        body_pos = rows[self._body_rows, :3]
        body_mat = _matrices(rows[self._body_rows, 3:7])
        moving = self._shape_rows >= 0
        shape_pos = np.concatenate([self.poses[2], self.poses[4]])
        shape_mat = np.concatenate([self.poses[3], self.poses[5]])
        if np.any(moving):
            on = self._shape_rows[moving]
            rotation = _matrices(rows[on, 3:7])
            shape_pos[moving] = rows[on, :3] + np.einsum(
                "nij,nj->ni", rotation, self._shape_pos[moving]
            )
            shape_mat[moving] = (rotation @ self._shape_mat[moving]).reshape(len(rotation), -1)
        planes = self._plane_count
        self.poses = (
            body_pos,
            # A scene of only static meshes has no bodies to pose.
            body_mat.reshape(-1, body_mat.shape[1] * body_mat.shape[2]),
            shape_pos[:planes],
            shape_mat[:planes],
            shape_pos[planes:],
            shape_mat[planes:],
        )

    def cast(
        self, origin: NDArray[np.float64], directions: NDArray[np.float64], max_range: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        dist, normals = self.native.cast(
            [float(x) for x in origin],
            np.ascontiguousarray(directions, dtype=np.float64),
            float(max_range),
            self.poses,
        )
        return dist, normals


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


def _release_freed_memory() -> None:
    """Hand the memory a scene load freed back to the system on Linux, where glibc keeps freed blocks in its heap until trimmed (macOS keeps them for the process's next allocations, and gives them back under memory pressure)."""
    gc.collect()
    if sys.platform == "linux":
        ctypes.CDLL("libc.so.6").malloc_trim(0)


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
    """The triangles a lidar sees of the world body's mesh geoms (each placed by its own offset and its mesh's scale, in no frame and with no reference pose, one geom per mesh), taken out of `spec` before MuJoCo compiles it: a compiled mesh's BVH, normals and polygons were most of a large scene's memory, and a ray scene casts none of them. A geom is seen as RayScene sees one: in `cast_group` (the scene's visible group, SCENE_VISUAL_GROUP, by default), and not fully transparent. Each taken mesh is left a hidden centimetre tetrahedron, since deleting from a spec copies the whole model."""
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


class RaySceneRaycaster:
    """sim2's lidar raycaster (its Raycaster protocol) on the Rust ray scene: the composed world compiled for queries (as MujocoRaycaster compiles it), posed from each WorldState, its rays cast by Embree."""

    def __init__(self, native_scene: Callable[..., Any] | None = None) -> None:
        # The native scene's constructor (sim2_ray_scene.Scene's signature); None: Embree's.
        self.native_scene = native_scene

    def load(
        self,
        scene: UsdModel,
        excluded_bodies: tuple[str, ...] = (),
        *,
        cast_group: int = SCENE_VISUAL_GROUP,
    ) -> None:
        spec = build_optical_scene(scene, cast_group=cast_group)
        world_triangles = take_world_meshes(spec, cast_group)
        geometry = MujocoGeometry(spec.compile(), scene_revision(scene))
        del spec
        geometry.select_surfaces(excluded_bodies)
        model = geometry.model
        # The static triangles are taken where the data puts them: the scene's bodies at their authored poses.
        mujoco.mj_kinematics(model, geometry.data)
        blind = {model.body(name).id for name in excluded_bodies}
        # cast_group only, as MujocoRaycaster casts: the surfaces a camera sees by default, or the colliders a physics-cast asks for.
        self._scene = RayScene(
            model,
            geometry.data,
            groups=(cast_group,),
            blind_to=blind,
            native_scene=self.native_scene,
            world_triangles=world_triangles,
        )
        del world_triangles
        # The bodies the native scene has a surface of.
        self.seen_bodies = frozenset(
            model.body(int(model.geom_bodyid[geom])).name
            for geom in range(model.ngeom)
            if _seen(model, geom, (cast_group,), blind)
        )
        self.body_ids, self._revision = geometry.body_ids, geometry.revision
        self._layout: tuple[str, ...] | None = None
        self._order = np.zeros(0, dtype=np.int64)
        # MuJoCo's model (every mesh, with its BVH) is most of a scene's memory and casts nothing here, so it is dropped: the native scene holds the triangles, and each sample poses what moves.
        del geometry, model
        _release_freed_memory()

    def set_poses(self, sample: WorldState) -> None:
        """Pose what moves from ``sample``, refusing one of another scene, as MujocoGeometry.set_poses does."""
        if sample.incremental or sample.model_revision != self._revision:
            raise ValueError("body pose sample does not match the resolved scene")
        layout = tuple(body_names(sample))
        if self._layout != layout:
            index = {name: row for row, name in enumerate(layout)}
            if len(layout) != len(self.body_ids) or index.keys() != set(self.body_ids):
                raise ValueError("body pose sample does not match the resolved scene")
            self._order = np.array([index[name] for name in self.body_ids], dtype=np.int64)
            self._layout = layout
        rows = body_rows(sample)[self._order, :7]
        if not np.isfinite(rows).all() or not np.allclose(
            np.linalg.norm(rows[:, ORIENTATION], axis=1), 1, atol=UNIT_QUATERNION_TOLERANCE
        ):
            raise ValueError("invalid body pose")
        self._scene.set_poses(rows)

    def cast(
        self,
        origins: NDArray[np.float64],
        directions: NDArray[np.float64],
        exclude_body: str | None = None,
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        if (
            origins.shape != directions.shape
            or origins.ndim != 2
            or origins.shape[1] != SPACE_DIMENSIONS
        ):
            raise ValueError("ray origins and directions must be matching N x 3 arrays")
        if exclude_body is not None:
            self.check_excluded(exclude_body)
        if len(origins) and not np.all(origins == origins[0]):
            raise ValueError("a ray scene casts from one origin at a time")
        if not len(origins):
            return np.zeros(0), np.zeros((0, 3))
        # Any finite hit counts (the lidar's range model cuts its returns); a miss is infinitely far, past the largest float.
        return self._scene.cast(origins[0], directions, sys.float_info.max)

    def check_excluded(self, body: str) -> None:
        """Both packed sweeps and individual casts require the mount to be invisible."""
        if body in self.seen_bodies:
            raise ValueError(f"a ray scene sees {body!r}: leave it out when it loads")

    def close(self) -> None:
        if hasattr(self, "_scene"):
            del self._scene
