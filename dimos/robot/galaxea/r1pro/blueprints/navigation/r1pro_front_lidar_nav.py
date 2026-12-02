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

"""Measured-LiDAR navigation with the R1's November 28, 2026 front mount.

This calibration belongs to the taped mount, not the factory robot. Recalibrate
after remounting. Set the sensor and host addresses through Mid360 CLI options.
"""

from math import radians

from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_nav import (
    TF_TOLERANCE_S,
    r1pro_nav,
)
from dimos.robot.galaxea.r1pro.config import R1PRO_MODEL, R1PRO_URDF_MANAGER_CONFIG
from dimos.robot.galaxea.r1pro.head_depth import R1ProHeadDepth
from dimos.robot.galaxea.r1pro.lio import R1ProLio, R1ProLioConfig
from dimos.robot.urdf_manager_point_clearing import UrdfManagerPointClearing

FRONT_LIDAR_FRAME = "lidar_front_link"
FRONT_LIDAR_MODEL = R1PRO_MODEL.with_fixed_frame(
    FRONT_LIDAR_FRAME,
    "base_link",
    xyz=(0.2330008028000329, 0.0028152248456707607, 0.24233276853694896),
    rpy=(radians(-1.3220900493218073), radians(38.94181970560928), radians(-1.3869074179487932)),
)

# Normal blueprint composition replaces modules by name and keeps their stream
# remappings. The mount TF and body filter must share the same robot definition.
r1pro_front_lidar_nav = autoconnect(
    r1pro_nav.disabled_modules(R1ProHeadDepth),
    mid360_for_pointlio(frame_id=R1ProLioConfig.model_fields["lidar_frame"].default),
    R1ProLio.blueprint(model=FRONT_LIDAR_MODEL, chassis_lidar_frame=FRONT_LIDAR_FRAME),
    UrdfManagerPointClearing.blueprint(
        **{**R1PRO_URDF_MANAGER_CONFIG, "model": FRONT_LIDAR_MODEL},
        tf_tolerance_s=TF_TOLERANCE_S,
        tf_forward_tolerance_s=TF_TOLERANCE_S,
    ),
)
