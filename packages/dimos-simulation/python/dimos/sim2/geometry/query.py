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

"""MuJoCo geometry-only adapter shared by native render and ray queries."""

import mujoco
import numpy as np

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.constants import ORIENTATION, POSITION, UNIT_QUATERNION_TOLERANCE
from dimos.sim2.state import body_names, body_rows


class MujocoGeometry:
    def __init__(self, model: mujoco.MjModel, revision: int) -> None:
        self.model = model
        self.data = mujoco.MjData(model)
        self.revision = revision
        self.body_ids = tuple(model.body(body).name for body in range(1, model.nbody))
        self._layout: tuple[str, ...] | None = None
        self._order: list[int] = []
        self.mocap_ids = np.asarray(
            [model.body(name).mocapid[0] for name in self.body_ids], dtype=int
        )
        if model.nq or model.nv or model.nu or np.any(self.mocap_ids < 0):
            raise ValueError("query geometry must not contain dynamics coordinates")

    def select_surfaces(self, excluded_bodies: tuple[str, ...] = ()) -> None:
        """Optical consumers see what MuJoCo's viewer shows, minus excluded bodies and the collision shapes of bodies that have visual surfaces."""
        model = self.model
        excluded = {model.body(name).id for name in excluded_bodies}
        shown = mujoco.MjvOption().geomgroup
        hidden_group = int(np.flatnonzero(shown == 0)[0])
        collides = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        visual_bodies = set(model.geom_bodyid[~collides].tolist())
        for geom in range(model.ngeom):
            group, body = model.geom_group[geom], int(model.geom_bodyid[geom])
            hidden = (
                not (0 <= group < len(shown) and shown[group])
                or body in excluded
                or (body != 0 and body in visual_bodies and collides[geom])
            )
            model.geom_group[geom] = hidden_group if hidden else 0

    def set_poses(self, sample: WorldState) -> None:
        if sample.incremental or sample.model_revision != self.revision:
            raise ValueError("body pose sample does not match the resolved scene")
        layout = tuple(body_names(sample))
        if self._layout != layout:
            index = {name: row for row, name in enumerate(layout)}
            if len(layout) != len(self.body_ids) or index.keys() != set(self.body_ids):
                raise ValueError("body pose sample does not match the resolved scene")
            self._order = [index[name] for name in self.body_ids]
            self._layout = layout
        rows = body_rows(sample)[self._order]
        position, orientation = rows[:, POSITION], rows[:, ORIENTATION]
        if not (np.isfinite(position).all() and np.isfinite(orientation).all()) or not np.allclose(
            np.linalg.norm(orientation, axis=1),
            1,
            atol=UNIT_QUATERNION_TOLERANCE,
            rtol=0,
        ):
            raise ValueError("invalid body pose")
        self.data.mocap_pos[self.mocap_ids] = position
        # x, y, z, w rows as MuJoCo's w, x, y, z.
        self.data.mocap_quat[self.mocap_ids] = np.roll(orientation, 1, axis=1)
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)
