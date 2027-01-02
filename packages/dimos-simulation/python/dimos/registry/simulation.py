# Copyright 2025-2027 Dimensional Inc.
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
    "habitat-connection": "dimos.simulation.habitat.connection.HabitatConnection",
    "logistics": "dimos.sim2.modules.scene.Logistics",
    "mujoco-arm-connection": "dimos.simulation.engines.mujoco_arm_connection.MujocoArmConnection",
    "mujoco-sim-module": "dimos.simulation.engines.mujoco_sim_module.MujocoSimModule",
    "native-camera": "dimos.sim2.sensors.camera.modules.native_camera.NativeCamera",
    "sim-camera-device": "dimos.sim2.sensors.camera.modules.camera.SimCameraDevice",
    "sim-hardware-module": "dimos.sim2.modules.hardware.SimHardwareModule",
    "sim-imu-module": "dimos.sim2.sensors.imu.modules.imu.SimImuModule",
    "sim-joint-encoder-module": "dimos.sim2.sensors.encoder.modules.encoder.SimJointEncoderModule",
    "sim-lidar-device": "dimos.sim2.sensors.lidar.modules.lidar.SimLidarDevice",
    "sim-module": "dimos.sim2.modules.sim.SimModule",
    "sim-scene": "dimos.sim2.modules.scene.SimScene",
    "sim-sensor": "dimos.sim2.modules.sensor.SimSensor",
    "sim2-lidar-native": "dimos.sim2.sensors.lidar.modules.native.Sim2LidarNative",
    "traffic-sim": "dimos.sim2.modules.traffic.TrafficSim",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
