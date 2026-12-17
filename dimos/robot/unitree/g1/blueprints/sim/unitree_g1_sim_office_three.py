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


"""Three simulated G1s in office 555 on MuJoCo, on its main, left and right spawn points, each walked by its own GR00T walker, and a room camera that sees all three.

Only ``main`` takes ``cmd_vel`` from outside its namespace, so what drives one G1 drives that one;
``left`` and ``right`` stand under their own walkers.
"""

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.hardware.hardware_module import Mount
from dimos.packages.sim2.modules.camera.module import SimCamera
from dimos.packages.sim2.modules.livox.module import LivoxSim
from dimos.packages.sim2.protocols.scene import SimScene
from dimos.packages.sim2.protocols.scenes import OFFICE_555
from dimos.packages.sim2.protocols.sim import on_mount, sim
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.walker import G1Walker

# Office 555 with its room camera mount, ``watching`` (a site of its USD), that sees its main, left and right spots.
Office555Watched = SimScene.of(
    OFFICE_555,
    "office_555/spawns/main",
    "office_555/spawns/left",
    "office_555/spawns/right",
    name="Office555Watched",
    watching="office_555/watching",
)


def _g1(spot: Mount, driven: bool) -> MetaBlueprint:
    return on_mount(
        autoconnect(
            G1BodySim.blueprint(attached_to=spot.name),
            G1Walker.blueprint(),
            LivoxSim.attach(G1BodySim.mounts.lidar),
            SimCamera.attach(G1BodySim.mounts.camera),
        ),
        spot,
        shared={"cmd_vel", "odom"} if driven else set(),
    )


office555_watched = Office555Watched.blueprint()

unitree_g1_sim_office_three = autoconnect(
    sim({"mujoco": MujocoSim.blueprint()}, default="mujoco"),
    Office555Watched.blueprint(),
    SimCamera.attach(Office555Watched.mounts.watching),
    _g1(Office555Watched.mounts.main, driven=True),
    _g1(Office555Watched.mounts.left, driven=False),
    _g1(Office555Watched.mounts.right, driven=False),
).global_config(robot_model="unitree_g1")
