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
    "habitat-nav": "dimos.simulation.habitat.blueprints:habitat_nav",
    "habitat-raycaster": "dimos.simulation.habitat.blueprints:habitat_raycaster",
    "habitat-teleop": "dimos.simulation.habitat.blueprints:habitat_teleop",
    "habitat-typesafe": "dimos.simulation.habitat.blueprints:habitat_typesafe",
    "habitat-voxel": "dimos.simulation.habitat.blueprints:habitat_voxel",
}


all_modules: dict[str, str] = {
    "habitat-connection": "dimos.simulation.habitat.connection.HabitatConnection",
    "mujoco-arm-connection": "dimos.simulation.engines.mujoco_arm_connection.MujocoArmConnection",
    "mujoco-g1-connection": "dimos.simulation.engines.mujoco_g1_connection.MujocoG1Connection",
    "mujoco-sim-module": "dimos.simulation.engines.mujoco_sim_module.MujocoSimModule",
    "sim-go2-world": "dimos.simulation.go2_sim.world.SimGo2World",
    "sim-m20-world": "dimos.simulation.m20_sim.world.SimM20World",
}


all_commands: dict[str, str] = {}
