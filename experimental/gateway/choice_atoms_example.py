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

"""One Go2 (DDS, on its Jetson) blueprint with nested choices: drive it, or navigate (and with which odometry)."""

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.hardware.sensors.lidar.pointlio.module import PointLio
from dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints import mid360_for_pointlio
from dimos.mapping.relocalization.cloud_relocalizer import MID360_NAV
from dimos.mapping.relocalization.module import PremapModule
from dimos.robot.unitree.go2.blueprints.navigation.go2_nav import _go2_nav
from dimos.robot.unitree.go2.dds.blueprints import (
    _MID360_KWARGS,
    _MID360_REMAPPINGS,
    HOST_ROUTER,
    JETSON,
    host_router,
)
from dimos.robot.unitree.go2.dds.module import GO2DDS
from dimos.robot.unitree.keyboard_teleop import KeyboardTeleop

go2 = (
    autoconnect(
        ChoiceAtom(
            name="mode",
            default="nav",
            choices={
                # the Go2's own streams, driven from this machine's keyboard
                "teleop": autoconnect(
                    GO2DDS.blueprint(**JETSON),
                    KeyboardTeleop.blueprint(publish_only_when_active=True),
                ),
                # the map + planners, on whichever odometry the nested choice picks
                "nav": autoconnect(
                    _go2_nav,
                    ChoiceAtom(
                        name="odometry",
                        default="pointlio",
                        choices={
                            # a Mid-360 on the back into Point-LIO; the Go2's own odometry and lidar renamed out of the way
                            "pointlio": autoconnect(
                                GO2DDS.blueprint(
                                    **_MID360_KWARGS, obstacle_avoidance=False
                                ).remappings(_MID360_REMAPPINGS),
                                mid360_for_pointlio(),
                                PointLio.blueprint(),
                                PremapModule.blueprint(
                                    world_frame="odom",
                                    live_cloud="local_map",
                                    relocalize=MID360_NAV,
                                ),
                            ),
                            # the Go2's built-in odometry and head L1 lidar, no extra sensor
                            "go2": GO2DDS.blueprint(**JETSON, obstacle_avoidance=False),
                        },
                    ),
                ).global_config(n_workers=11),
            },
        ),
    )
    .global_config(transport="zenoh", zenoh_connect=HOST_ROUTER, robot_model="unitree_go2")
    .requirements(host_router)
)
