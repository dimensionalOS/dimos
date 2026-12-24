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

all_blueprints: dict[str, str] = {}


all_modules: dict[str, str] = {
    "habitat-connection": "dimos.simulation.habitat.connection.HabitatConnection",
    "mujoco-arm-connection": "dimos.simulation.engines.mujoco_arm_connection.MujocoArmConnection",
    "mujoco-sim-module": "dimos.simulation.engines.mujoco_sim_module.MujocoSimModule",
}


all_commands: dict[str, str] = {
    "real2sim": "dimos.simulation.subcommands.real2sim",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.perception.fiducial.rgbd": "dimos-perception",
    "dimos.perception.survey.appearance": "dimos-perception",
    "dimos.perception.survey.calibration": "dimos-perception",
    "dimos.perception.survey.capture": "dimos-perception",
    "dimos.perception.survey.check_views": "dimos-perception",
    "dimos.perception.survey.depth": "dimos-perception",
    "dimos.perception.survey.joint": "dimos-perception",
    "dimos.perception.survey.landmarks": "dimos-perception",
    "dimos.perception.survey.lidar": "dimos-perception",
    "dimos.perception.survey.measure": "dimos-perception",
    "dimos.perception.survey.planes": "dimos-perception",
    "dimos.perception.survey.prepare": "dimos-perception",
    "dimos.perception.survey.stereo": "dimos-perception",
    "dimos.perception.survey.video": "dimos-perception",
}
