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
import sys
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.m20_sim2.sensors.native import ray_scene_native
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.geometry.query import MujocoGeometry

_BOX_CORNERS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
_BOX_FACES = np.array(
    [
        [0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4],
        [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5],
    ]
)  # fmt: skip
_PLANE = int(mujoco.mjtGeom.mjGEOM_PLANE)
_TRIANGULATED = (int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_MESH))
_CASTABLE = frozenset(
    {
        int(mujoco.mjtGeom.mjGEOM_PLANE),
        int(mujoco.mjtGeom.mjGEOM_SPHERE),
        int(mujoco.mjtGeom.mjGEOM_CAPSULE),
        int(mujoco.mjtGeom.mjGEOM_ELLIPSOID),  # type: ignore[attr-defined]  # MuJoCo 4.0
        int(mujoco.mjtGeom.mjGEOM_CYLINDER),
        *_TRIANGULATED,
    }
)

Poses = tuple[NDArray[np.float64], ...]


class RayScene:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        groups: Collection[int],
        blind_to: Collection[int] = (),
        native_scene: Callable[..., Any] | None = None,
    ) -> None:
        """A cast of what `model`'s geoms in `groups` show, posed from `data`, without the bodies in `blind_to`, by `native_scene` (sim2_ray_scene.Scene's constructor, Embree's when None)."""
        self._data = data
        seen = [g for g in range(model.ngeom) if _seen(model, g, groups, blind_to)]
        unsupported = {int(model.geom_type[g]) for g in seen} - _CASTABLE
        if unsupported:
            names = sorted(mujoco.mjtGeom(t).name for t in unsupported)  # type: ignore[call-arg, attr-defined]  # MuJoCo 4.0
            raise ValueError(f"a ray scene cannot cast against {names} geoms")
        moves = {g: bool(model.body_weldid[model.geom_bodyid[g]] != 0) for g in seen}
        kind = {g: int(model.geom_type[g]) for g in seen}
        static = [g for g in seen if kind[g] in _TRIANGULATED and not moves[g]]
        fixed_vertices, fixed_faces = (
            _triangles(model, data, static, np.eye(4))
            if static
            else (np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64))
        )
        by_body: dict[int, list[int]] = {}
        for g in seen:
            if kind[g] in _TRIANGULATED and moves[g]:
                by_body.setdefault(int(model.geom_bodyid[g]), []).append(g)
        self._bodies = np.array(sorted(by_body), dtype=np.int64)
        meshes = [
            _triangles(model, data, by_body[body], _pose(data, body)) for body in self._bodies
        ]
        self._planes = np.array([g for g in seen if kind[g] == _PLANE], dtype=np.int64)
        self._rounded = np.array(
            [g for g in seen if kind[g] not in _TRIANGULATED and kind[g] != _PLANE], dtype=np.int64
        )
        # Open3D's RaycastingScene took float32 triangles, and the Rust scene takes them as it did.
        self.native = (native_scene or ray_scene_native().Scene)(
            (fixed_vertices.astype(np.float32), fixed_faces.astype(np.uint32)),
            # Each body's triangles with the radius about its origin that holds them.
            [
                (
                    vertices.astype(np.float32),
                    faces.astype(np.uint32),
                    float(np.linalg.norm(vertices, axis=1).max()),
                )
                for vertices, faces in meshes
            ],
            model.geom_size[self._planes],
            (
                [int(model.geom_type[g]) for g in self._rounded],
                model.geom_size[self._rounded],
                [float(model.geom_rbound[g]) for g in self._rounded],
            ),
        )

    def poses(self) -> Poses:
        """Where the data poses the moving bodies, planes and rounded geoms now: what a cast reads besides its rays."""
        data = self._data
        return (
            data.xpos[self._bodies],
            data.xmat[self._bodies],
            data.geom_xpos[self._planes],
            data.geom_xmat[self._planes],
            data.geom_xpos[self._rounded],
            data.geom_xmat[self._rounded],
        )

    def cast(
        self, origin: NDArray[np.float64], directions: NDArray[np.float64], max_range: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        dist, normals = self.native.cast(
            [float(x) for x in origin],
            np.ascontiguousarray(directions, dtype=np.float64),
            float(max_range),
            self.poses(),
        )
        return dist, normals


def _seen(
    model: mujoco.MjModel, g: int, groups: Collection[int], blind_to: Collection[int]
) -> bool:
    """Whether a cast over `groups` hits geom g: mj_ray skips a fully transparent geom too."""
    material = model.geom_matid[g]
    alpha = model.mat_rgba[material, 3] if material >= 0 else model.geom_rgba[g, 3]
    return (
        int(model.geom_group[g]) in groups
        and int(model.geom_bodyid[g]) not in blind_to
        and alpha > 0
    )


def _pose(data: mujoco.MjData, body: int) -> NDArray[np.float64]:
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = data.xmat[body].reshape(3, 3), data.xpos[body]
    return pose


def _mesh(model: mujoco.MjModel, g: int) -> tuple[NDArray[np.float64], NDArray[np.int64]]:
    """A geom's triangles in its own frame: a box's from its half sizes, a mesh's as compiled."""
    if model.geom_type[g] == int(mujoco.mjtGeom.mjGEOM_BOX):
        return _BOX_CORNERS * model.geom_size[g], _BOX_FACES
    mesh = model.geom_dataid[g]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    face_start, face_count = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
    return (
        model.mesh_vert[start : start + count].astype(np.float64),
        model.mesh_face[face_start : face_start + face_count].astype(np.int64),
    )


def _triangles(
    model: mujoco.MjModel, data: mujoco.MjData, geoms: list[int], frame: NDArray[np.float64]
) -> tuple[NDArray[np.float64], NDArray[np.int64]]:
    """The geoms' triangles, as posed in `data`, in the frame whose world pose is `frame`."""
    vertices, faces, offset = [], [], 0
    rotation, position = frame[:3, :3], frame[:3, 3]
    for g in geoms:
        local, triangles = _mesh(model, g)
        world = local @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        vertices.append((world - position) @ rotation)
        faces.append(triangles + offset)
        offset += len(local)
    return np.concatenate(vertices), np.concatenate(faces)


class RaySceneRaycaster:
    """sim2's lidar raycaster (its Raycaster protocol) on the Rust ray scene: the composed world compiled for queries (as MujocoRaycaster compiles it), posed from each WorldState, its rays cast by Embree."""

    def __init__(self, native_scene: Callable[..., Any] | None = None) -> None:
        # The native scene's constructor (sim2_ray_scene.Scene's signature); None: Embree's.
        self.native_scene = native_scene

    def load(self, scene: UsdModel, excluded_bodies: tuple[str, ...] = ()) -> None:
        self.geometry = MujocoGeometry(
            build_scene(scene, kinematic=True).compile(), scene_revision(scene)
        )
        self.geometry.select_surfaces(excluded_bodies)
        model = self.geometry.model
        # The static triangles are taken where the data puts them: the scene's bodies at their authored poses.
        mujoco.mj_kinematics(model, self.geometry.data)  # type: ignore[attr-defined]  # MuJoCo 4.0
        blind = {model.body(name).id for name in excluded_bodies}
        # group 0 only, as MujocoRaycaster casts: the surfaces a camera sees, never the hidden colliders
        self._scene = RayScene(
            model, self.geometry.data, groups=(0,), blind_to=blind, native_scene=self.native_scene
        )
        self._seen_bodies = {
            int(model.geom_bodyid[g]) for g in range(model.ngeom) if _seen(model, g, (0,), blind)
        }

    def set_poses(self, sample: WorldState) -> None:
        self.geometry.set_poses(sample)

    def cast(
        self,
        origins: NDArray[np.float64],
        directions: NDArray[np.float64],
        exclude_body: str | None = None,
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        if origins.shape != directions.shape or origins.ndim != 2 or origins.shape[1] != 3:
            raise ValueError("ray origins and directions must be matching N x 3 arrays")
        # a lidar casts from its own body; the scene leaves bodies out when it loads, so it takes only one it does not see
        if (
            exclude_body is not None
            and self.geometry.model.body(exclude_body).id in self._seen_bodies
        ):
            raise ValueError(f"a ray scene sees {exclude_body!r}: leave it out when it loads")
        if len(origins) and not np.all(origins == origins[0]):
            raise ValueError("a ray scene casts from one origin at a time")
        if not len(origins):
            return np.zeros(0), np.zeros((0, 3))
        # Any finite hit counts (the lidar's range model cuts its returns); a miss is infinitely far, past the largest float.
        return self._scene.cast(origins[0], directions, sys.float_info.max)

    def close(self) -> None:
        pass
