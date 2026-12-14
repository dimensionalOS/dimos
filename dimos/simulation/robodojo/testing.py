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

"""A fake RoboDojo environment for tests: arm plant, step counting, and drawn boxes.

``fake_connection.FakeRoboDojoConnection`` runs it behind the RoboDojo connection in a dimOS
stack, as the simulator would be. ``RoboDojoKinematics`` is the fake simulator's ground truth
(where its arms and cameras are); the robot API has no kinematics of its own and reads the
same poses from the tf ManipulationModule publishes.
"""

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.perception.camera_view import CameraView
from dimos.robot.manipulators.arx_x5.cameras import x5_camera_infos, x5_cameras
from dimos.robot.manipulators.arx_x5.config import SIDES, X5_LINKS, x5_frame
from dimos.simulation.robodojo.observation import CAMERA_NAMES
from dimos.simulation.robodojo.rig import ROBODOJO_RIG, RoboDojoRig, robodojo_dual_x5_model_config
from dimos.utils.transform_utils import pose_to_matrix

FloatArray = NDArray[np.float64]

MAGENTA = (255, 0, 255)


class RoboDojoKinematics:
    """The fake simulator's FK and camera models for both arms (its ground truth).

    Configurations are 12-vectors, left arm then right arm. Every arm link, both grasp
    points and every camera frame can be posed.
    """

    def __init__(self, rig: RoboDojoRig = ROBODOJO_RIG) -> None:
        self.rig = rig
        config = robodojo_dual_x5_model_config(rig)
        self.joint_names: tuple[str, ...] = tuple(config.joint_names)
        self._cameras = x5_cameras(rig)
        frames = [
            *(x5_frame(side, name) for side in SIDES for name in (*X5_LINKS, "grasp_point")),
            *(camera.frame for camera in self._cameras.values()),
        ]
        self._fk = PinocchioFK(config.model, self.joint_names, config.base_link, frames)

    def tip_frame(self, side: str) -> str:
        """The arm's grasp point (its planning group's tip)."""
        return x5_frame(side, "grasp_point")

    def frame_poses(self, q: FloatArray, frames: list[str]) -> dict[str, FloatArray]:
        """4x4 world poses of ``frames`` for configuration ``q``."""
        poses = self._fk.frame_poses([float(v) for v in q], frames)
        return {frame: pose_to_matrix(pose) for frame, pose in poses.items()}

    def tip_pose(self, q: FloatArray, side: str) -> FloatArray:
        """4x4 world pose of the arm's grasp point (its planning group's tip)."""
        frame = self.tip_frame(side)
        return self.frame_poses(q, [frame])[frame]

    def cameras(self, q: FloatArray) -> dict[str, CameraView]:
        """The three cameras posed for configuration ``q``, by RoboDojo's names.

        The simulator's ground truth, for the fake env's pictures and tests; the robot API
        poses its cameras from tf instead.
        """
        poses = self.frame_poses(q, [camera.frame for camera in self._cameras.values()])
        infos = x5_camera_infos(self.rig)
        return {
            name: CameraView(infos[name], poses[camera.frame], name)
            for name, camera in self._cameras.items()
        }


@dataclass
class Box:
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw_deg: float = 0.0

    def corners(self) -> FloatArray:
        half = np.asarray(self.size) / 2
        signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        rotation = Rotation.from_euler("z", self.yaw_deg, degrees=True).as_matrix()
        return np.asarray((signs * half) @ rotation.T + np.asarray(self.center), dtype=np.float64)


class FakeTaskEnv:
    """Arms that cover 90% of each commanded step; the table stops the grasp point."""

    def __init__(
        self,
        kinematics: RoboDojoKinematics,
        step_lim: int = 800,
        boxes: list[Box] | None = None,
        instruction: str = "Test the arms.",
    ) -> None:
        self.kin = kinematics
        self.boxes = boxes or []
        self.instruction = instruction
        self.q = np.zeros(12)
        self.grippers = {side: 1.0 for side in SIDES}
        self.step_lim = step_lim
        self.take_action_cnt = [0]
        self.ended = False

    def get_obs(self) -> dict[str, Any]:
        return {
            "vision": self._render() if self.boxes else {},
            "state": {
                **{
                    f"{s}_arm_joint_state": self.q[6 * i : 6 * i + 6].astype(np.float32)
                    for i, s in enumerate(SIDES)
                },
                **{f"{s}_ee_joint_state": [self.grippers[s]] for s in SIDES},
                **{f"{s}_ee_pose": np.zeros(7, dtype=np.float32) for s in SIDES},
            },
            "instruction": self.instruction,
            "extra_info": {"detailed_instruction": "Move a bit."},
            "additional_info": {
                "dimos": {
                    "step": self.take_action_cnt[0],
                    "step_limit": self.step_lim,
                    "task_name": "fake",
                }
            },
        }

    def take_action(self, action: dict[str, Any]) -> None:
        target = np.concatenate(
            [np.asarray(action[f"{s}_arm_joint_state"], dtype=float) for s in SIDES]
        )
        reached = self.q + 0.9 * (target - self.q)
        for index, side in enumerate(SIDES):
            arm = reached.copy()
            tip = self.kin.tip_pose(arm, side)[:3, 3]
            if tip[2] >= self.kin.rig.table_z + 0.03:
                self.q[6 * index : 6 * index + 6] = reached[6 * index : 6 * index + 6]
            grip = float(np.asarray(action[f"{side}_ee_joint_state"]).reshape(-1)[0])
            self.grippers[side] += float(np.clip(grip - self.grippers[side], -0.175, 0.175))
        self.take_action_cnt[0] += 1

    def is_episode_end(self) -> bool:
        return self.ended or self.take_action_cnt[0] >= self.step_lim

    def _render(self) -> dict[str, Any]:
        import cv2  # heavy native extension: imported where it is used

        cameras = self.kin.cameras(self.q)
        vision = {}
        for name in CAMERA_NAMES:
            camera = cameras[name]
            image = np.full((camera.height, camera.width, 3), 90, np.uint8)
            for box in self.boxes:
                uv, depth = camera.project(box.corners())
                if np.all(depth > 0):
                    hull = cv2.convexHull(np.round(uv).astype(np.int32))
                    cv2.fillConvexPoly(image, hull, MAGENTA)
            vision[name] = {"color": image}
        return vision
