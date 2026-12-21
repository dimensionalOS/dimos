# Copyright 2026 Dimensional Inc.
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

"""Code-as-Policy primitives, perception, and continuous recorder for AgileX Piper."""

from dimos.robot.manipulators.piper.code_policy.calibration_data import (
    DATASET_HOME_JOINTS,
    PARK_JOINTS,
    PiperHCalibration,
    T_to_pose6,
    fk_T,
    inv_T,
    pose6_to_T,
    solve_ik_bounded,
)
from dimos.robot.manipulators.piper.code_policy.perception import (
    BinDetection,
    ClothCandidate,
    PerceptionSummary,
    TennisBallDetection,
    analyze_camera_frame,
    detect_bin_2d,
    detect_occluding_cloth_2d,
    detect_tennis_ball_2d,
    workspace_mask_from_3d_bounds,
)
from dimos.robot.manipulators.piper.code_policy.recorder import CaPRunRecorder
from dimos.robot.manipulators.piper.code_policy.runtime import PiperCodePolicyEnv

__all__ = [
    "DATASET_HOME_JOINTS",
    "PARK_JOINTS",
    "BinDetection",
    "CaPRunRecorder",
    "ClothCandidate",
    "PerceptionSummary",
    "PiperCodePolicyEnv",
    "PiperHCalibration",
    "T_to_pose6",
    "TennisBallDetection",
    "analyze_camera_frame",
    "detect_bin_2d",
    "detect_occluding_cloth_2d",
    "detect_tennis_ball_2d",
    "fk_T",
    "inv_T",
    "pose6_to_T",
    "solve_ik_bounded",
    "workspace_mask_from_3d_bounds",
]
