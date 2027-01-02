# Copyright 2025-2026 Dimensional Inc.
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

# This file is auto-generated. Do not edit manually.
# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "demo-pico-body-tracking": "dimos.teleop.webxr.blueprints:demo_pico_body_tracking",
    "teleop-phone": "dimos.teleop.phone.blueprints:teleop_phone",
    "teleop-webxr-rerun": "dimos.teleop.webxr.blueprints:teleop_webxr_rerun",
}


all_modules: dict[str, str] = {
    "arm-command-module": "dimos.teleop.hosted.arm_command.ArmCommandModule",
    "arm-teleop-module": "dimos.teleop.webxr.extensions.ArmTeleopModule",
    "camera-mux-module": "dimos.teleop.hosted.camera_mux.CameraMuxModule",
    "go2-teleop-module": "dimos.teleop.webxr.extensions.Go2TeleopModule",
    "hand-teleop-module": "dimos.teleop.webxr.extensions.HandTeleopModule",
    "headset-feed-module": "dimos.teleop.webxr.headset_feed.HeadsetFeedModule",
    "hosted-stats-module": "dimos.teleop.hosted.hosted_stats.HostedStatsModule",
    "keyboard-teleop-module": "dimos.teleop.keyboard.keyboard_teleop_module.KeyboardTeleopModule",
    "map-compress-module": "dimos.teleop.hosted.map_compress.MapCompressModule",
    "phone-teleop-module": "dimos.teleop.phone.phone_teleop_module.PhoneTeleopModule",
    "simple-phone-teleop": "dimos.teleop.phone.phone_extensions.SimplePhoneTeleop",
    "sonic-web-xr-teleop-module": "dimos.teleop.webxr.modules.sonic.SonicWebXRTeleopModule",
    "teleop-recorder": "dimos.teleop.utils.recorder.TeleopRecorder",
    "twist-teleop-module": "dimos.teleop.webxr.extensions.TwistTeleopModule",
    "video-arm-teleop-module": "dimos.teleop.webxr.extensions.VideoArmTeleopModule",
    "web-xr-teleop-module": "dimos.teleop.webxr.module.WebXRTeleopModule",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
