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

"""The walking G1 and the Mid-360 in its head in the simulated world."""

from __future__ import annotations

from dataclasses import replace
from functools import cache, partial
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.core.core import rpc
from dimos.navigation.embodiment.g1 import G1
from dimos.robot.unitree.g1.blueprints._nav import WORLD_FRAME
from dimos.robot.unitree.g1.config import G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.simulation.g1_sim.body import LeggedG1, g1_spec
from dimos.simulation.g1_sim.policy import G1Policy
from dimos.simulation.scenes.procedural import Scene
from dimos.simulation.sensors.mid360.lidar import HOUSING_HALF_EXTENTS, sim_mid360
from dimos.simulation.sim_world.body import BodyShape, Rig, Sensor
from dimos.simulation.sim_world.world import Sim, SimWorld, SimWorldConfig

# the walking policy climbs 3 cm every time and trips on 5 cm
STEP_LIMIT = 0.03
# the pelvis's height standing in the policy's default pose, knees bent
STAND_HEIGHT = 0.76
# the real G1 at the sim policy's step and stance, so the sim's planners route around what it cannot climb
SIM_G1 = replace(G1, steppable=STEP_LIMIT, base_height=STAND_HEIGHT)
# the top of the head, at its highest while walking
CLEARANCE_HEIGHT = 1.3
# the hands, the widest part of the standing robot
HALF_WIDTH = 0.25
# the head's bounds in the pelvis frame, standing
HEAD_CENTER = (0.035, 0.0, 0.425)
HEAD_HALF_EXTENTS = (0.073, 0.078, 0.105)
# Point-LIO's blind range, past the shoulders 0.2 m from the lidar
LIO_BLIND_RANGE = 0.5
# the robot's connection stops on a command older than this
COMMAND_TIMEOUT = 0.3


def _mount() -> tuple[str, NDArray[np.float64], NDArray[np.float64]]:
    """The link the lidar is fixed to and the lidar's own frame in it, from the robot's description."""
    joints = {joint.child_link: joint for joint in G1_TF_MODEL.load().joints}
    link, pose = G1_LIDAR_FRAME, np.eye(4)
    while (joint := joints[link]).type == "fixed":
        link, pose = joint.parent_link, joint.origin() @ pose
    return link, pose[:3, 3].copy(), pose[:3, :3].copy()


SHAPE = BodyShape(
    half_width=HALF_WIDTH,
    headroom=CLEARANCE_HEIGHT,
    step=STEP_LIMIT,
    base_height=STAND_HEIGHT,
    top_center=HEAD_CENTER,
    top_rotation=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
    top_half_extents=HEAD_HALF_EXTENTS,
    lying_parts=("trunk", "leg", "arm"),
)


@cache
def g1_rig() -> Rig:
    """The G1 with the Mid-360 where the robot's description mounts it."""
    body, xyz, rotation = _mount()
    # the lidar looks out from inside the head, which is part of the torso's mesh
    mid360 = Sensor(
        "mid360",
        xyz,
        rotation,
        sim_mid360,
        HOUSING_HALF_EXTENTS,
        lio_blind_range=LIO_BLIND_RANGE,
        sees_mount=False,
        body=body,
    )
    return Rig(
        spec=g1_spec,
        base_body="pelvis",
        sensors=(mid360,),
        shape=SHAPE,
        command_timeout=COMMAND_TIMEOUT,
        # the sim's odometry is ground truth, placing the lidar in the nav frame as Point-LIO does
        world_frame=WORLD_FRAME,
        odom_child_frame=G1_LIDAR_FRAME,
        cloud_frame="sensor",
    )


class SimG1WorldConfig(SimWorldConfig):
    policy: Path | None = None


class SimG1World(SimWorld):
    """A generated scene with the walking G1 and its simulated Mid-360, paced to the wall clock."""

    config: SimG1WorldConfig

    @property
    def rig(self) -> Rig:
        return g1_rig()

    @rpc
    def start(self) -> None:
        path = self.config.policy
        self._policy = G1Policy.load() if path is None else G1Policy(path)
        super().start()

    def _build(self, scene: Scene, seed: int) -> Sim:
        return Sim(scene, seed, self.rig, partial(LeggedG1, policy=self._policy))
