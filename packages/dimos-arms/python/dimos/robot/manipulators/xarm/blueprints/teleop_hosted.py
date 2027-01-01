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

"""Hosted teleop of the xArm — Cloudflare broker, coordinator-driven.

The operator drives from WebXR or the browser. Operator-facing planes ride
Cloudflare transports, and all modules share one worker, so those transports
resolve to a single session.
"""

from __future__ import annotations

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.transport import CloudflareTransport, CloudflareVideoTransport
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.manipulators.xarm.blueprints.teleop import (
    coordinator_teleop_xarm6,
    coordinator_teleop_xarm7,
)
from dimos.robot.manipulators.xarm.modules.hosted_cameras import FrontCamera, WristCamera
from dimos.teleop.hosted.arm_command import ArmCommandModule
from dimos.teleop.hosted.camera_mux import CameraMuxModule
from dimos.teleop.hosted.hosted_stats import HostedStatsModule
from dimos.teleop.hosted.robot_type import RobotType

teleop_hosted_xarm6 = (
    autoconnect(
        ArmCommandModule.blueprint(),
        HostedStatsModule.blueprint(),
        CameraMuxModule.blueprint(cameras=["cam1", "cam2"]),
        coordinator_teleop_xarm6,
        FrontCamera.blueprint(frame_id="front", enable_depth=False, enable_pointcloud=False),
        WristCamera.blueprint(frame_id="wrist", enable_depth=False, enable_pointcloud=False),
    )
    .remappings(
        [
            (FrontCamera, "color_image", "cam1"),
            (WristCamera, "color_image", "cam2"),
            (ArmCommandModule, "right_controller_output", "cartesian_command"),
        ]
    )
    .transports(
        {
            ("cmd_raw", bytes): CloudflareTransport.spec("cmd_unreliable"),
            ("state_json", bytes): CloudflareTransport.spec(
                "state_reliable", robot_type=RobotType.ARM
            ),
            ("camera_select", bytes): CloudflareTransport.spec("state_reliable"),
            ("mux_image", Image): CloudflareVideoTransport.spec(),
            ("telemetry_out", bytes): CloudflareTransport.spec("state_reliable_back"),
            ("cmd_ack", bytes): CloudflareTransport.spec("state_reliable_back"),
        }
    )
    .global_config(viewer="none", n_workers=1)  # one process → one CF session
)


teleop_hosted_xarm7 = (
    autoconnect(
        ArmCommandModule.blueprint(),
        HostedStatsModule.blueprint(),
        CameraMuxModule.blueprint(cameras=["cam1", "cam2"]),
        coordinator_teleop_xarm7,
        FrontCamera.blueprint(frame_id="front", enable_depth=False, enable_pointcloud=False),
        WristCamera.blueprint(frame_id="wrist", enable_depth=False, enable_pointcloud=False),
    )
    .remappings(
        [
            (FrontCamera, "color_image", "cam1"),
            (WristCamera, "color_image", "cam2"),
            (ArmCommandModule, "right_controller_output", "cartesian_command"),
        ]
    )
    .transports(
        {
            ("cmd_raw", bytes): CloudflareTransport.spec("cmd_unreliable"),
            ("state_json", bytes): CloudflareTransport.spec(
                "state_reliable", robot_type=RobotType.ARM
            ),
            ("camera_select", bytes): CloudflareTransport.spec("state_reliable"),
            ("mux_image", Image): CloudflareVideoTransport.spec(),
            ("telemetry_out", bytes): CloudflareTransport.spec("state_reliable_back"),
            ("cmd_ack", bytes): CloudflareTransport.spec("state_reliable_back"),
        }
    )
    .global_config(viewer="none", n_workers=1)  # one process → one CF session
)
