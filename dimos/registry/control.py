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
    "coordinator-basic": "dimos.control.blueprints.basic:coordinator_basic",
    "coordinator-flowbase": "dimos.control.blueprints.mobile:coordinator_flowbase",
    "coordinator-flowbase-keyboard-teleop": "dimos.control.blueprints.mobile:coordinator_flowbase_keyboard_teleop",
    "coordinator-mobile-manip-mock": "dimos.control.blueprints.mobile:coordinator_mobile_manip_mock",
    "coordinator-mock-twist-base": "dimos.control.blueprints.mobile:coordinator_mock_twist_base",
}


all_modules: dict[str, str] = {
    "benchmarker": "dimos.control.benchmarking.benchmark.Benchmarker",
    "calibration-module": "dimos.control.calibration.module.CalibrationModule",
    "control-coordinator": "dimos.control.coordinator.ControlCoordinator",
    "flow-base-coordinator": "dimos.control.blueprints.mobile.FlowBaseCoordinator",
    "path-following-coordinator": "dimos.control.path_following_coordinator.PathFollowingCoordinator",
    "teleop-control-coordinator": "dimos.control.teleop_coordinator.TeleopControlCoordinator",
}


all_commands: dict[str, str] = {}
