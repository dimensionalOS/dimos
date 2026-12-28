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
    "m20-sim2": "dimos.m20_sim2.blueprints.m20_sim2:m20_sim2",
    "m20-sim2-walk": "dimos.m20_sim2.blueprints.m20_sim2:m20_sim2_walk",
}


all_modules: dict[str, str] = {
    "aic-loop": "dimos.m20_sim2.scenes.modules.aic_loop.AicLoop",
    "m20-airy-sim": "dimos.m20_sim2.sensors.modules.airy.M20AirySim",
    "m20-body": "dimos.m20_sim2.modules.robot.M20Body",
    "m20-camera-sim": "dimos.m20_sim2.sensors.modules.cameras.M20CameraSim",
    "m20-controller-sim": "dimos.m20_sim2.modules.controller.M20ControllerSim",
    "m20-h264-encoder-sim": "dimos.m20_sim2.sensors.modules.cameras.M20H264EncoderSim",
    "m20-lidar-render-module": "dimos.m20_sim2.sensors.modules.lidar_render.M20LidarRenderModule",
    "m20-yesense-imu-sim": "dimos.m20_sim2.sensors.modules.yesense.M20YesenseImuSim",
    "sim-slam": "dimos.m20_sim2.modules.slam.SimSlam",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
