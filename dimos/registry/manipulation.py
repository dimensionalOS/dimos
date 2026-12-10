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

all_blueprints: dict[str, str] = {}


all_modules: dict[str, str] = {
    "cartesian-motion-controller": "dimos.manipulation.control.servo_control.cartesian_motion_controller.CartesianMotionController",
    "grasp-gen-x-module": "dimos.manipulation.grasping.grasp_gen_x.module.GraspGenXModule",
    "grasp-generator-module": "dimos.manipulation.grasping.grasp_generator_module.GraspGeneratorModule",
    "heuristic-grasp-module": "dimos.manipulation.grasping.heuristic_grasp.HeuristicGraspModule",
    "joint-trajectory-controller": "dimos.manipulation.control.trajectory_controller.joint_trajectory_controller.JointTrajectoryController",
    "manipulation-localize": "dimos.manipulation.manipulation_localize.ManipulationLocalize",
    "manipulation-module": "dimos.manipulation.manipulation_module.ManipulationModule",
    "manipulation-skills": "dimos.manipulation.manipulation_skills.ManipulationSkills",
    "pick-and-place-module": "dimos.manipulation.pick_and_place_module.PickAndPlaceModule",
    "urdf-manager-point-clearing": "dimos.robot.urdf_manager_point_clearing.UrdfManagerPointClearing",
}


all_commands: dict[str, str] = {}
