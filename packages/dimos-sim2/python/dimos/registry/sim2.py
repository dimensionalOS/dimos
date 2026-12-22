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
    "sim2-pedestrians-demo": "dimos.sim2.blueprints.pedestrian_demo:sim2_pedestrians_demo",
}


all_modules: dict[str, str] = {
    "chase-camera": "dimos.sim2.modules.camera.chase.ChaseCamera",
    "collision-counter": "dimos.sim2.modules.collisions.module.CollisionCounter",
    "dim-sim-sim": "dimos.sim2.modules.dimsim.module.DimSimSim",
    "h264-camera-sim": "dimos.sim2.modules.camera.h264.H264CameraSim",
    "livox-sim": "dimos.sim2.modules.livox.module.LivoxSim",
    "mujoco-sim": "dimos.sim2.modules.mujoco.module.MujocoSim",
    "native-camera": "dimos.sim2.modules.camera.native.NativeCamera",
    "pedestrian-sim": "dimos.sim2.modules.pedestrian.module.PedestrianSim",
    "sim-body": "dimos.sim2.modules.body.module.SimBody",
    "sim-camera": "dimos.sim2.modules.camera.module.SimCamera",
    "sim-hardware": "dimos.sim2.modules.sim.SimHardware",
    "sim-imu": "dimos.sim2.modules.imu.module.SimImu",
    "sim-imu-angles": "dimos.sim2.modules.imu.module.SimImuAngles",
    "sim-l1": "dimos.sim2.modules.l1.module.SimL1",
    "sim-sensor": "dimos.sim2.modules.sim.SimSensor",
    "sim-slam": "dimos.sim2.modules.sim_slam.module.SimSlam",
    "traffic-sim": "dimos.sim2.modules.traffic.module.TrafficSim",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
