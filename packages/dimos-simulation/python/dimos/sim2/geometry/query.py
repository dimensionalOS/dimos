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


class MujocoGeometry:
    def __init__(self, model: mujoco.MjModel, revision: int) -> None:
        self.model = model
        self.data = mujoco.MjData(model)
        self.revision = revision
        self.body_ids = tuple(model.body(body).name for body in range(1, model.nbody))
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
