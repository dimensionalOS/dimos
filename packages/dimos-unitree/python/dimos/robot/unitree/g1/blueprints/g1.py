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
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.robot.unitree.g1.blueprints._nav import MAP_FRAME, g1_nav_stack, g1_relocalization
from dimos.robot.unitree.g1.config import G1, G1_LIDAR_FRAME, G1_TF_MODEL
from dimos.robot.unitree.g1.modules.connection import G1Connection
from dimos.robot.urdf_manager import UrdfManager

g1 = autoconnect(
    mid360_for_pointlio(frame_id=G1_LIDAR_FRAME, host_ip=G1.lidar_host_ip, lidar_ip=G1.lidar_ip),
    PointLio.blueprint(frame_id=MAP_FRAME, sensor_frame_id=G1_LIDAR_FRAME),
    G1Connection.blueprint().remappings([(G1Connection, "joint_state", "coordinator_joint_state")]),
    # Point-LIO places the lidar in map, so the URDF hangs from the lidar down to base_link.
    UrdfManager.blueprint(model=G1_TF_MODEL, root_frame=G1_LIDAR_FRAME),
    g1_nav_stack(odom_frame=MAP_FRAME),
    g1_relocalization(),
    # One per module, so no two share a Python process (and its GIL).
).global_config(n_workers=10, robot_model="unitree_g1")
