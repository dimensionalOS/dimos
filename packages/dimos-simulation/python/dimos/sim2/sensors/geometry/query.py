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

"""MuJoCo geometry-only adapter shared by native render and ray queries."""

import mujoco
import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.state import EntityIds, wall_time_ns
from dimos.sim2.utils.poses import pose_array


def scene_poses(
    sample: WorldState,
    revision: int,
    paths: tuple[str, ...],
    entities: EntityIds,
    *,
    tolerance: float = 1e-6,
) -> NDArray[np.float64]:
    """Gather the poses of a full acquisition in the renderer's model order."""
    if sample.incremental or sample.model_revision != revision:
        raise ValueError("body pose sample does not match the resolved scene")
    entities.learn(sample)
    poses = {entities.by_id.get(body.entity_id): body.pose for body in sample.bodies}
    if len(poses) != len(sample.bodies) or poses.keys() != set(paths):
        raise ValueError("body pose sample does not match the resolved scene")
    rows = np.array([pose_array(poses[path]) for path in paths]).reshape(-1, 7)
    if not np.isfinite(rows).all() or not np.allclose(
        np.linalg.norm(rows[:, 3:], axis=1), 1, atol=tolerance
    ):
        raise ValueError("invalid body pose")
    return rows


class MujocoGeometry:
    def __init__(self, model: mujoco.MjModel, revision: int) -> None:
        self.model = model
        self.data = mujoco.MjData(model)
        self.revision = revision
        self.body_ids = tuple(model.body(i).name for i in range(1, model.nbody))
        self.entities = EntityIds()
        self.mocap_ids = np.asarray(
            [model.body(name).mocapid[0] for name in self.body_ids], dtype=int
        )
        if model.nq or model.nv or model.nu or np.any(self.mocap_ids < 0):
            raise ValueError("query geometry must not contain dynamics coordinates")

    def select_surfaces(self, excluded_bodies: tuple[str, ...] = ()) -> None:
        """Optical consumers use visual surfaces instead of collision envelopes."""
        model = self.model
        excluded = {model.body(name).id for name in excluded_bodies}
        visual_bodies = {
            int(model.geom_bodyid[i])
            for i in range(model.ngeom)
            if model.geom_contype[i] == model.geom_conaffinity[i] == 0
        }
        for i in range(model.ngeom):
            body = int(model.geom_bodyid[i])
            hidden = (
                model.geom_group[i] >= 3
                or body in excluded
                or (
                    body != 0
                    and body in visual_bodies
                    and (model.geom_contype[i] or model.geom_conaffinity[i])
                )
            )
            model.geom_group[i] = 3 if hidden else 0

    def set_poses(self, sample: WorldState) -> None:
        values = scene_poses(sample, self.revision, self.body_ids, self.entities)
        self.data.mocap_pos[self.mocap_ids] = values[:, :3]
        self.data.mocap_quat[self.mocap_ids] = values[:, [6, 3, 4, 5]]
        self.data.time = wall_time_ns(sample) / 1e9
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
