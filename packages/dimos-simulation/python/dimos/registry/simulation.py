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
    "sim2-basic": "dimos.sim2.examples.blueprints.basic:sim2_basic",
}


all_modules: dict[str, str] = {
    "basic-scene": "dimos.sim2.examples.modules.scene.BasicScene",
    "camera-render-module": "dimos.sim2.sensors.camera.modules.render_module.CameraRenderModule",
    "habitat-connection": "dimos.simulation.habitat.connection.HabitatConnection",
    "lidar-render-module": "dimos.sim2.sensors.lidar.modules.render_module.LidarRenderModule",
    "logistics": "dimos.sim2.modules.scene.Logistics",
    "mujoco-arm-connection": "dimos.simulation.engines.mujoco_arm_connection.MujocoArmConnection",
    "mujoco-sim-module": "dimos.simulation.engines.mujoco_sim_module.MujocoSimModule",
    "sim-camera-module": "dimos.sim2.sensors.camera.modules.camera.SimCameraModule",
    "sim-color-camera-module": "dimos.sim2.sensors.camera.modules.camera.SimColorCameraModule",
    "sim-compressed-camera-module": "dimos.sim2.sensors.camera.modules.camera.SimCompressedCameraModule",
    "sim-depth-camera-module": "dimos.sim2.sensors.camera.modules.camera.SimDepthCameraModule",
    "sim-hardware-module": "dimos.sim2.modules.hardware.SimHardwareModule",
    "sim-imu-module": "dimos.sim2.sensors.imu.modules.imu.SimImuModule",
    "sim-joint-encoder-module": "dimos.sim2.sensors.encoder.modules.encoder.SimJointEncoderModule",
    "sim-lidar-device": "dimos.sim2.sensors.lidar.modules.lidar.SimLidarDevice",
    "sim-lidar-module": "dimos.sim2.sensors.lidar.modules.lidar.SimLidarModule",
    "sim-module": "dimos.sim2.modules.sim.SimModule",
    "sim-scene": "dimos.sim2.modules.scene.SimScene",
    "sim-sensor": "dimos.sim2.modules.sensor.SimSensor",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
