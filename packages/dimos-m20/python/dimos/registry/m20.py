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
    "m20": "dimos.m20.blueprints.m20:m20",
    "m20-sim-dimpi5-loop-0": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_0",
    "m20-sim-dimpi5-loop-10": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_10",
    "m20-sim-dimpi5-loop-100": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_100",
    "m20-sim-dimpi5-loop-1000": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_1000",
    "m20-sim-dimpi5-loop-models": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_models",
    "m20-sim-dimpi5-loop-traffic": "dimos.m20.blueprints.m20_sim_dimpi5_loop:m20_sim_dimpi5_loop_traffic",
}


all_modules: dict[str, str] = {
    "echo": "dimos.m20.modules.hosts_smoke.module.Echo",
    "m20-airy": "dimos.m20.modules.airy.module.M20Airy",
    "m20-airy-sim": "dimos.m20.modules.airy.sim.M20AirySim",
    "m20-camera-relay": "dimos.m20.modules.vendor.camera.M20CameraRelay",
    "m20-connection": "dimos.m20.modules.vendor.connection.M20Connection",
    "m20-controller": "dimos.m20.modules.controller.module.M20Controller",
    "m20-controller-client": "dimos.m20.modules.controller.service.M20ControllerClient",
    "m20-controller-sim": "dimos.m20.modules.controller.sim.M20ControllerSim",
    "m20-ctrl-mcu": "dimos.m20.modules.ctrlmcu.module.M20CtrlMcu",
    "m20-ctrl-mcu-sim": "dimos.m20.modules.ctrlmcu.sim.M20CtrlMcuSim",
    "m20-dock-detector": "dimos.m20.modules.controller.dock_detector.M20DockDetector",
    "m20-standing-joint-state": "dimos.m20.modules.vendor.model.M20StandingJointState",
    "m20-yesense-imu": "dimos.m20.modules.yesense.module.M20YesenseImu",
    "m20-yesense-imu-sim": "dimos.m20.modules.yesense.sim.M20YesenseImuSim",
    "ping": "dimos.m20.modules.hosts_smoke.module.Ping",
    "rockchip-h264-camera": "dimos.m20.modules.rockchip_h264.module.RockchipH264Camera",
    "rockchip-h264-camera-sim": "dimos.m20.modules.rockchip_h264.sim.RockchipH264CameraSim",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
