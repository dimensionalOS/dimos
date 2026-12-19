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

"""Sensor rays cast in Rust (./rust): static triangles in one Embree BVH, each moving body's in its own frame, and MuJoCo's planes and rounded geoms as mj_ray casts them (mj_multiRay over office 555's 4150 geoms costs ~60 ms a scan)."""

from collections.abc import Collection
from pathlib import Path

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.modules.view_sensor.native import ray_scene_native
from dimos.packages.sim2.modules.view_sensor.world_shapes import read_world_shapes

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
        int(mujoco.mjtGeom.mjGEOM_ELLIPSOID),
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
    ) -> None:
        """A cast of what `model`'s geoms in `groups` show, posed from `data`, without the bodies in `blind_to`."""
        self._data = data
        seen = [g for g in range(model.ngeom) if _seen(model, g, groups, blind_to)]
        unsupported = {int(model.geom_type[g]) for g in seen} - _CASTABLE
        if unsupported:
            names = sorted(mujoco.mjtGeom(t).name for t in unsupported)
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
        self.native = ray_scene_native().Scene(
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

    @classmethod
    def from_shapes(
        cls,
        path: Path,
        data: mujoco.MjData,
        groups: Collection[int],
        blind_to: Collection[int] = (),
    ) -> "RayScene":
        """A cast of what a shapes file (world_shapes) shows, its bodies posed from ``data`` of the physics model it was written with (the same bodies)."""
        _, arrays = read_world_shapes(path)
        shapes = _ShapesModel(arrays)
        return cls(shapes, _ShapesData(shapes, data), groups, blind_to)  # type: ignore[arg-type]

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


class _ShapesModel:
    """A shapes file's arrays under the names RayScene reads off an MjModel."""

    def __init__(self, arrays: dict[str, NDArray[np.generic]]) -> None:
        self.ngeom = len(arrays["geom_type"])
        self.geom_type, self.geom_group = arrays["geom_type"], arrays["geom_group"]
        self.geom_bodyid, self.body_weldid = arrays["geom_body"], arrays["body_weld"]
        self.geom_size, self.geom_rbound = arrays["geom_size"], arrays["geom_rbound"]
        self.geom_pos, self.geom_quat = arrays["geom_pos"], arrays["geom_quat"]
        self.geom_dataid = arrays["geom_mesh"]
        self.geom_matid = np.full(self.ngeom, -1)
        self.mat_rgba = np.zeros((0, 4))
        self.geom_rgba = np.zeros((self.ngeom, 4))
        self.geom_rgba[:, 3] = arrays["geom_alpha"]
        for name in ("vertadr", "vertnum", "faceadr", "facenum", "vert", "face"):
            setattr(self, f"mesh_{name}", arrays[f"mesh_{name}"])


class _ShapesData:
    """An MjData's body poses, with each shapes-file geom posed on its body."""

    def __init__(self, shapes: _ShapesModel, data: mujoco.MjData) -> None:
        self._shapes, self._data = shapes, data
        self._rotations = np.zeros((shapes.ngeom, 9))
        for geom in range(shapes.ngeom):
            mujoco.mju_quat2Mat(self._rotations[geom], np.asarray(shapes.geom_quat[geom], float))

    @property
    def xpos(self) -> NDArray[np.float64]:
        return self._data.xpos

    @property
    def xmat(self) -> NDArray[np.float64]:
        return self._data.xmat

    @property
    def geom_xpos(self) -> NDArray[np.float64]:
        body = self._shapes.geom_bodyid
        turn = self._data.xmat[body].reshape(-1, 3, 3)
        return np.einsum("gij,gj->gi", turn, self._shapes.geom_pos) + self._data.xpos[body]

    @property
    def geom_xmat(self) -> NDArray[np.float64]:
        turn = self._data.xmat[self._shapes.geom_bodyid].reshape(-1, 3, 3)
        return (turn @ self._rotations.reshape(-1, 3, 3)).reshape(-1, 9)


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
