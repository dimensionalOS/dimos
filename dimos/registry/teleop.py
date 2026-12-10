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
# Run `pytest dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "demo-pico-body-tracking": "dimos.teleop.webxr.blueprints:demo_pico_body_tracking",
    "teleop-hosted-go2-multicam": "dimos.teleop.hosted.blueprints.cloudflare:teleop_hosted_go2_multicam",
    "teleop-hosted-go2-transport": "dimos.teleop.hosted.blueprints.cloudflare:teleop_hosted_go2_transport",
    "teleop-hosted-xarm6": "dimos.teleop.hosted.blueprints.cloudflare:teleop_hosted_xarm6",
    "teleop-hosted-xarm7": "dimos.teleop.hosted.blueprints.cloudflare:teleop_hosted_xarm7",
    "teleop-phone": "dimos.teleop.phone.blueprints:teleop_phone",
    "teleop-phone-go2": "dimos.teleop.phone.blueprints:teleop_phone_go2",
    "teleop-phone-go2-fleet": "dimos.teleop.phone.blueprints:teleop_phone_go2_fleet",
    "teleop-webxr-a1z": "dimos.teleop.webxr.blueprints:teleop_webxr_a1z",
    "teleop-webxr-dual": "dimos.teleop.webxr.blueprints:teleop_webxr_dual",
    "teleop-webxr-hand-xarm7": "dimos.teleop.webxr.blueprints:teleop_webxr_hand_xarm7",
    "teleop-webxr-piper": "dimos.teleop.webxr.blueprints:teleop_webxr_piper",
    "teleop-webxr-rerun": "dimos.teleop.webxr.blueprints:teleop_webxr_rerun",
    "teleop-webxr-xarm6": "dimos.teleop.webxr.blueprints:teleop_webxr_xarm6",
    "teleop-webxr-xarm7": "dimos.teleop.webxr.blueprints:teleop_webxr_xarm7",
    "teleop-webxr-xarm7-video": "dimos.teleop.webxr.blueprints:teleop_webxr_xarm7_video",
}


all_modules: dict[str, str] = {
    "arm-command-module": "dimos.teleop.hosted.arm_command.ArmCommandModule",
    "arm-teleop-module": "dimos.teleop.webxr.extensions.ArmTeleopModule",
    "camera-mux-module": "dimos.teleop.hosted.camera_mux.CameraMuxModule",
    "front-camera": "dimos.teleop.hosted.blueprints.cloudflare.FrontCamera",
    "go2-audio-bridge-module": "dimos.teleop.hosted.go2_audio_bridge.Go2AudioBridgeModule",
    "go2-command-module": "dimos.teleop.hosted.go2_command.Go2CommandModule",
    "go2-teleop-module": "dimos.teleop.webxr.extensions.Go2TeleopModule",
    "hand-teleop-module": "dimos.teleop.webxr.extensions.HandTeleopModule",
    "headset-feed-module": "dimos.teleop.webxr.headset_feed.HeadsetFeedModule",
    "hosted-stats-module": "dimos.teleop.hosted.hosted_stats.HostedStatsModule",
    "keyboard-teleop-module": "dimos.teleop.keyboard.keyboard_teleop_module.KeyboardTeleopModule",
    "map-compress-module": "dimos.teleop.hosted.map_compress.MapCompressModule",
    "phone-teleop-module": "dimos.teleop.phone.phone_teleop_module.PhoneTeleopModule",
    "simple-phone-teleop": "dimos.teleop.phone.phone_extensions.SimplePhoneTeleop",
    "teleop-recorder": "dimos.teleop.utils.recorder.TeleopRecorder",
    "twist-teleop-module": "dimos.teleop.webxr.extensions.TwistTeleopModule",
    "video-arm-teleop-module": "dimos.teleop.webxr.extensions.VideoArmTeleopModule",
    "web-xr-teleop-module": "dimos.teleop.webxr.module.WebXRTeleopModule",
    "wrist-camera": "dimos.teleop.hosted.blueprints.cloudflare.WristCamera",
}


all_commands: dict[str, str] = {}
