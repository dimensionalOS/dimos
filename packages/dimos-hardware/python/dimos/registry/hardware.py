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
    "demo-camera": "dimos.hardware.sensors.camera.module:demo_camera",
    "demo-esp32-gesture": "dimos.hardware.controllers.esp32_gesture.blueprints.demo_esp32_gesture:demo_esp32_gesture",
    "demo-mid360-pcap-replay": "dimos.hardware.sensors.lidar.livox.livox_blueprints:demo_mid360_pcap_replay",
    "demo-virtual-mid360-pointlio": "dimos.hardware.sensors.lidar.virtual_mid360.blueprints:demo_virtual_mid360_pointlio",
    "mid360": "dimos.hardware.sensors.lidar.livox.livox_blueprints:mid360",
    "mid360-pointlio": "dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints:mid360_pointlio",
    "mid360-pointlio-replay": "dimos.hardware.sensors.lidar.pointlio.pointlio_blueprints:mid360_pointlio_replay",
    "oak-camera-vis": "dimos.hardware.sensors.camera.oak.blueprints:oak_camera_vis",
    "orbbec-camera-vis": "dimos.hardware.sensors.camera.orbbec.blueprints:orbbec_camera_vis",
    "real-sense-camera-vis": "dimos.hardware.sensors.camera.realsense.blueprints:real_sense_camera_vis",
}


all_modules: dict[str, str] = {
    "airy": "dimos.hardware.sensors.lidar.robosense.module.Airy",
    "gstreamer-camera-module": "dimos.hardware.sensors.camera.gstreamer.gstreamer_camera.GstreamerCameraModule",
    "hardware-module": "dimos.hardware.hardware_module.HardwareModule",
    "joycon-connection-module": "dimos.hardware.controllers.joycon.joycon_module.JoyconConnectionModule",
    "mid360-pcap-recorder": "dimos.hardware.sensors.lidar.virtual_mid360.recorder.Mid360PcapRecorder",
    "oak-camera": "dimos.hardware.sensors.camera.oak.camera.OakCamera",
    "orbbec-camera": "dimos.hardware.sensors.camera.orbbec.camera.OrbbecCamera",
    "orbbec-mount-tf": "dimos.hardware.sensors.camera.orbbec.blueprints.OrbbecMountTf",
    "point-lio": "dimos.hardware.sensors.lidar.pointlio.module.PointLio",
    "pointlio-recorder": "dimos.hardware.sensors.lidar.pointlio.recorder.PointlioRecorder",
    "real-sense-camera": "dimos.hardware.sensors.camera.realsense.camera.RealSenseCamera",
    "real-sense-mount-tf": "dimos.hardware.sensors.camera.realsense.blueprints.RealSenseMountTf",
    "rockchip-h264-cameras": "dimos.hardware.sensors.camera.rockchip_h264.module.RockchipH264Cameras",
    "v4-l2-camera": "dimos.hardware.sensors.camera.v4l2.module.V4L2Camera",
    "virtual-mid360": "dimos.hardware.sensors.lidar.virtual_mid360.module.VirtualMid360",
    "webcam-module": "dimos.hardware.sensors.camera.module.WebcamModule",
    "yesense-imu": "dimos.hardware.sensors.imu.yesense.module.YesenseImu",
    "zed-camera": "dimos.hardware.sensors.camera.zed.camera.ZEDCamera",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
