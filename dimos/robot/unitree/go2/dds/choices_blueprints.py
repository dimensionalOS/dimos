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

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.robot.unitree.go2.blueprints.navigation.go2_nav import _go2_nav
from dimos.robot.unitree.go2.dds.blueprints import (
    HOST_ROUTER,
    JETSON,
    _go2_nav_stack,
    host_router,
)
from dimos.robot.unitree.go2.dds.module import GO2DDS
from dimos.robot.unitree.keyboard_teleop import KeyboardTeleop

# keyboard driving always; navigation and its odometry are choices (--choice navigation=off, --choice odometry=go2)
go2_dds_choices = (
    autoconnect(
        GO2DDS.blueprint(**JETSON),
        KeyboardTeleop.blueprint(publish_only_when_active=True),
        ChoiceAtom(
            name="navigation",
            default="on",
            choices={
                "off": autoconnect(),
                "on": autoconnect(
                    ChoiceAtom(
                        name="odometry",
                        default="pointlio",
                        choices={
                            # go2-nav's stack: its GO2DDS replaces the one above, odometry and lidar renamed out of Point-LIO's way
                            "pointlio": _go2_nav_stack.global_config(n_workers=11),
                            # the Go2's built-in odometry and head L1 lidar, no extra sensor
                            "go2": autoconnect(
                                _go2_nav, GO2DDS.blueprint(**JETSON, obstacle_avoidance=False)
                            ),
                        },
                    )
                    # keys go through MovementManager, which hands cmd_vel to nav or the keyboard
                ).remappings([(KeyboardTeleop, "cmd_vel", "tele_cmd_vel")]),
            },
        ),
    )
    .global_config(
        transport="zenoh",
        zenoh_connect=HOST_ROUTER,
        robot_model="unitree_go2",
    )
    .requirements(host_router)
)
