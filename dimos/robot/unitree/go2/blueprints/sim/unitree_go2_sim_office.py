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

"""A simulated Go2 in office 555 on MuJoCo (or DimSim: --choice sim=dimsim), on the streams a real Go2's GO2Connection has: drive it from Controller."""

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.packages.sim2.modules.l1.module import SimL1
from dimos.packages.sim2.protocols.environments import OFFICE_555
from dimos.packages.sim2.protocols.sim import on_mount
from dimos.packages.sim2_dimsim.modules.dimsim.module import DimSimSim
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSim
from dimos.robot.unitree.go2.webrtc_sim import Go2FrontCameraSim, Go2WebRtcSim

unitree_go2_sim_office = autoconnect(
    ChoiceAtom(
        name="sim",
        default="mujoco",
        choices={
            "mujoco": MujocoSim.blueprint(env=OFFICE_555),
            "dimsim": DimSimSim.blueprint(env=OFFICE_555),
        },
    ),
    on_mount(
        autoconnect(
            Go2WebRtcSim.blueprint(attached_to=OFFICE_555.mounts.main.name),
            # Its L1's voxel map at 10 Hz, as a real Go2's GO2Connection sends it.
            on_mount(
                SimL1.blueprint(attached_to=Go2WebRtcSim.mounts.l1.name, period=0.1),
                Go2WebRtcSim.mounts.l1,
                shared={"lidar"},
            ),
            # Its front camera's frames, as a real Go2's GO2Connection sends them.
            on_mount(
                Go2FrontCameraSim.blueprint(attached_to=Go2WebRtcSim.mounts.camera_link.name),
                Go2WebRtcSim.mounts.camera_link,
                shared={"color_image", "camera_info"},
            ),
        ),
        OFFICE_555.mounts.main,
        # Where a real Go2's GO2Connection has them, so what drives or draws one drives or draws this.
        shared={"cmd_vel", "odom", "lidar", "color_image", "camera_info"},
    ),
)
