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

"""Three pedestrians walking about a 12 m room on MuJoCo, seen by a Livox Mid-360 on a pedestal at its center and a camera in its corner."""

from pathlib import Path

from dimos.core.coordination.blueprints import autoconnect
from dimos.packages.sim2.modules.camera.module import SimCamera
from dimos.packages.sim2.modules.livox.module import LivoxSim
from dimos.packages.sim2.modules.pedestrian.module import PedestrianSim
from dimos.packages.sim2.protocols.scene import Environment
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim

# The demo room: spawn points `lidar` (on the pedestal), `walker_a`, `walker_b` and `walker_c` (on the floor, each with room for a person), and its corner camera's prim as the mount `watching`.
PEDESTRIAN_ROOM = Environment(
    Path(__file__).parent / "pedestrian_room.usda",
    watching="pedestrian_room/watching",
)
MOUNTS = PEDESTRIAN_ROOM.mounts

sim2_pedestrians_demo = autoconnect(
    MujocoSim.blueprint(env=PEDESTRIAN_ROOM),
    # Back and forth past the pedestal's south side.
    PedestrianSim.attach(MOUNTS.walker_a, route=[(0.0, 0.0), (5.5, 0.0)]),
    # East along the north wall, then south toward the pedestal, and back.
    PedestrianSim.attach(MOUNTS.walker_b, route=[(0.0, 0.0), (5.0, 0.0), (5.0, -2.5)], speed=1.1),
    # Around a 2 x 3 m loop in the south-east corner, one way then the other.
    PedestrianSim.attach(
        MOUNTS.walker_c,
        route=[(0.0, 0.0), (0.0, 3.0), (-2.0, 3.0), (-2.0, 0.0), (0.0, 0.0)],
        pause=0.5,
    ),
    LivoxSim.attach(MOUNTS.lidar),
    SimCamera.attach(MOUNTS.watching),
)
