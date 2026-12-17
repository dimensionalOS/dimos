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

"""Measured G1 keypoints from the encoder and pelvis observations."""

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.manip_config import G1_MANIPULATION_MODEL
from dimos.robot.unitree.g1.motion_reference import (
    KEYPOINT_NAMES,
    FloatArray,
    KeypointPoses,
    finite,
    quaternion,
)


class KeypointKinematics:
    """Compose encoder FK with the same world pelvis pose used by inference."""

    def __init__(self) -> None:
        self.fk = PinocchioFK(G1_MANIPULATION_MODEL, G1_JOINT_NAMES, "pelvis", KEYPOINT_NAMES)

    def local(self, joints: FloatArray) -> KeypointPoses:
        poses = self.fk.frame_poses(joints.tolist(), KEYPOINT_NAMES)
        points = [poses[name] for name in KEYPOINT_NAMES]
        return KeypointPoses(
            positions=np.array([tuple(pose.position) for pose in points]),
            orientations=np.array(
                [
                    [pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z]
                    for pose in points
                ]
            ),
        )

    def world(
        self, joints: FloatArray, root_position: FloatArray, root_orientation: FloatArray
    ) -> KeypointPoses:
        return self.to_world(self.local(joints), root_position, root_orientation)

    @staticmethod
    def to_world(
        local: KeypointPoses, root_position: FloatArray, root_orientation: FloatArray
    ) -> KeypointPoses:
        """Place one FK result in the world while retaining its pelvis-relative coordinates."""
        position = finite(root_position, (3,), "world root position")
        rotation = Rotation.from_quat(
            quaternion(root_orientation, "world root orientation"), scalar_first=True
        )
        return KeypointPoses(
            positions=rotation.apply(local.positions) + position,
            orientations=(
                rotation * Rotation.from_quat(local.orientations, scalar_first=True)
            ).as_quat(scalar_first=True),
        )
