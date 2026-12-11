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

"""Continuous controller retargeting into robot joint references for Humanoid-GPT.

The released tracker takes complete robot joint poses, not sparse VR points.
This adapter solves both wrist references continuously; no clutch or grip gates.
"""

from typing import Any

import numpy as np
from numpy.typing import NDArray
import pinocchio as pin
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import POLICY_DT
from dimos.manipulation.planning.kinematics.pinocchio_ik import (
    PinocchioFK,
    PinocchioIK,
    PinocchioIKConfig,
)
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL, G1_JOINT_NAMES
from dimos.teleop.utils.teleop_transforms import WEBXR_TO_ROBOT_FRAME
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot

FRAMES = ("left_wrist_yaw_link", "right_wrist_yaw_link", "torso_link")


class WristRetargeter:
    def __init__(self) -> None:
        self.fk = PinocchioFK(G1_JOINT_MODEL, G1_JOINT_NAMES, "pelvis", FRAMES)
        self.model = pin.buildModelFromXML(G1_JOINT_MODEL.load().xml)
        self.solvers: list[tuple[PinocchioIK, list[int], list[int]]] = []
        self.reference = np.zeros(29, dtype=np.float64)
        self.error = 0.0

    def calibrate(self, joints: NDArray[Any]) -> NDArray[np.float64]:
        self.reference = np.asarray(joints, dtype=np.float64).copy()
        full = pin.neutral(self.model)
        names = list(G1_JOINT_NAMES)
        for name, value in zip(names, joints, strict=True):
            full[self.model.joints[self.model.getJointId(name)].idx_q] = value
        self.solvers.clear()
        for side, indices in (("left", list(range(15, 22))), ("right", list(range(22, 29)))):
            enabled = {self.model.getJointId(names[i]) for i in indices}
            locked = [i for i in range(1, self.model.njoints) if i not in enabled]
            model = pin.buildReducedModel(self.model, locked, full)
            solver = PinocchioIK(
                model,
                model.createData(),
                model.getJointId(f"g1/{side}_wrist_yaw"),
                PinocchioIKConfig(max_iter=16, eps=0.005, damp=0.001, dt=0.5, max_velocity=1.0),
            )
            order = [model.joints[model.getJointId(names[i])].idx_q for i in indices]
            self.solvers.append((solver, indices, order))
        poses = self.fk.frame_poses(joints.tolist(), FRAMES)
        return np.array([[*poses[f].position, *poses[f].orientation] for f in FRAMES])

    def solve(
        self, positions: NDArray[Any], orientations_wxyz: NDArray[Any]
    ) -> NDArray[np.float32]:
        positions = positions.reshape(3, 3)
        rotations = Rotation.from_quat(orientations_wxyz.reshape(3, 4), scalar_first=True)
        errors = []
        for hand, (solver, indices, order) in enumerate(self.solvers):
            initial = np.zeros(solver.nq)
            initial[order] = self.reference[indices]
            target = pin.SE3(rotations[hand].as_matrix(), positions[hand])
            result, _, error = solver.solve(target, initial)
            result = np.clip(
                result, solver.model.lowerPositionLimit, solver.model.upperPositionLimit
            )
            delta = np.clip(
                result[order] - self.reference[indices], -2.0 * POLICY_DT, 2.0 * POLICY_DT
            )
            self.reference[indices] += delta
            errors.append(error)
        self.error = max(errors, default=0.0)
        return self.reference.astype(np.float32)


BODY_FRAMES = (
    "left_wrist_yaw_link",
    "right_wrist_yaw_link",
    "left_ankle_roll_link",
    "right_ankle_roll_link",
    "torso_link",
)
BODY_JOINTS = (
    "left-hand-wrist",
    "right-hand-wrist",
    "left-foot-ankle",
    "right-foot-ankle",
    "spine-upper",
)


class BodyRetargeter:
    """Calibrated multi-frame IK for a complete WebXR skeleton, producing G1 qpos.

    This is a DimOS input adapter, not an upstream sparse-pose policy interface.
    Missing hips or feet prevent entry rather than fabricating tracked legs.
    """

    def __init__(self) -> None:
        self.model = pin.buildModelFromXML(G1_JOINT_MODEL.load().xml)
        self.data = self.model.createData()
        self.indices = [self.model.joints[self.model.getJointId(n)].idx_q for n in G1_JOINT_NAMES]
        self.frames = [self.model.getFrameId(n) for n in BODY_FRAMES]
        self.q = pin.neutral(self.model)
        self.basis = Rotation.from_matrix(WEBXR_TO_ROBOT_FRAME[:3, :3])
        self.initial_human: list[tuple[np.ndarray, Rotation]] | None = None
        self.initial_robot: list[Any] = []
        self.initial_hip: tuple[np.ndarray, Rotation] | None = None
        self.robot_root = np.zeros(7)
        self.scale = 1.0
        self.error = 0.0

    def _human(
        self, snapshot: BodyTrackingSnapshot
    ) -> tuple[list[tuple[np.ndarray, Rotation]], np.ndarray, Rotation]:
        required = ("hips", *BODY_JOINTS)
        if snapshot.joints is None or any(n not in snapshot.joints for n in required):
            raise ValueError(
                "Full-body tracking needs hips, both wrists, both ankles and spine-upper"
            )
        poses = snapshot.joints
        if abs(np.linalg.norm(poses["hips"].orientation) - 1) > 0.01:
            raise ValueError("Invalid body joint orientation: hips")
        hip = self.basis.apply(poses["hips"].position)
        hip_rotation = self.basis * Rotation.from_quat(poses["hips"].orientation) * self.basis.inv()
        points = []
        for name in BODY_JOINTS:
            pose = poses[name]
            if abs(np.linalg.norm(pose.orientation) - 1) > 0.01:
                raise ValueError(f"Invalid body joint orientation: {name}")
            points.append(
                (
                    hip_rotation.inv().apply(self.basis.apply(pose.position) - hip),
                    hip_rotation.inv()
                    * self.basis
                    * Rotation.from_quat(pose.orientation)
                    * self.basis.inv(),
                )
            )
        return points, hip, hip_rotation

    def calibrate(self, snapshot: BodyTrackingSnapshot, robot_qpos: np.ndarray) -> None:
        points, hip, hip_rotation = self._human(snapshot)
        height = float(np.mean([np.linalg.norm(points[i][0]) for i in (2, 3)]))
        if height < 0.3:
            raise ValueError("Invalid pelvis-to-ankle tracking scale")
        self.scale = float(robot_qpos[2] / height)
        self.initial_human = points
        self.initial_hip = (hip, hip_rotation)
        self.robot_root = robot_qpos[:7].copy()
        self.q[self.indices] = robot_qpos[7:]
        pin.framesForwardKinematics(self.model, self.data, self.q)
        self.initial_robot = [self.data.oMf[i].copy() for i in self.frames]

    def solve(self, snapshot: BodyTrackingSnapshot) -> np.ndarray:
        if self.initial_human is None or self.initial_hip is None:
            raise ValueError("Body tracking has not been calibrated")
        points, hip, hip_rotation = self._human(snapshot)
        targets = []
        for (position, orientation), (initial, initial_rotation), robot in zip(
            points, self.initial_human, self.initial_robot, strict=True
        ):
            delta = orientation * initial_rotation.inv()
            targets.append(
                pin.SE3(
                    delta.as_matrix() @ robot.rotation,
                    robot.translation + self.scale * (position - initial),
                )
            )
        initial_q = self.q.copy()
        for _ in range(12):
            pin.computeJointJacobians(self.model, self.data, self.q)
            pin.updateFramePlacements(self.model, self.data)
            errors, jacobians = [], []
            for frame, target in zip(self.frames, targets, strict=True):
                delta = self.data.oMf[frame].actInv(target)
                error = pin.log6(delta).vector
                jacobian = pin.getFrameJacobian(self.model, self.data, frame, pin.LOCAL)
                errors.append(error)
                jacobians.append(-pin.Jlog6(delta.inverse()) @ jacobian)
            error = np.concatenate(errors)
            jacobian = np.vstack(jacobians)
            self.error = float(np.linalg.norm(error))
            if self.error < 0.01:
                break
            velocity = -jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + 0.01 * np.eye(len(error)), error
            )
            self.q = pin.integrate(self.model, self.q, np.clip(velocity, -0.1, 0.1))
            self.q = np.clip(self.q, self.model.lowerPositionLimit, self.model.upperPositionLimit)
        self.q = initial_q + np.clip(self.q - initial_q, -2 * POLICY_DT, 2 * POLICY_DT)
        old_hip, old_rotation = self.initial_hip
        root_rotation = Rotation.from_quat(self.robot_root[3:7], scalar_first=True)
        root = self.robot_root.copy()
        root[:3] += root_rotation.apply(old_rotation.inv().apply(hip - old_hip)) * self.scale
        root[3:7] = (root_rotation * old_rotation.inv() * hip_rotation).as_quat(scalar_first=True)
        return np.asarray(np.concatenate([root, self.q[self.indices]]), dtype=np.float32)
