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

"""G1 navigation on the robot: Point-LIO off the Mid-360 into the 3D navigation stack, walked by the stock controller."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.robot.unitree.g1.blueprints._nav import WORLD_FRAME, g1_nav_rerun_config, g1_nav_stack
from dimos.robot.unitree.g1.config import G1, G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.robot.unitree.g1.effectors.high_level.dds_sdk import G1HighLevelDdsSdk
from dimos.robot.unitree.g1.g1_joint_state import G1JointState
from dimos.robot.urdf_manager import UrdfManager
from dimos.visualization.vis_module import vis_module

g1 = autoconnect(
    mid360_for_pointlio(frame_id=G1_LIDAR_FRAME, host_ip=G1.lidar_host_ip, lidar_ip=G1.lidar_ip),
    PointLio.blueprint(frame_id=WORLD_FRAME, sensor_frame_id=G1_LIDAR_FRAME),
    G1JointState.blueprint(),
    # Point-LIO places the lidar in the world, so the URDF hangs from the lidar down to base_link.
    UrdfManager.blueprint(model=G1_TF_MODEL, root_frame=G1_LIDAR_FRAME),
    G1HighLevelDdsSdk.blueprint(),
    g1_nav_stack(),
    vis_module(viewer_backend=global_config.viewer, rerun_config=g1_nav_rerun_config()),
    # One per module, so no two share a Python process (and its GIL).
).global_config(n_workers=11, robot_model="unitree_g1")
