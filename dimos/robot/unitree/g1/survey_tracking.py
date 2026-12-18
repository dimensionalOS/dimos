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


"""Local MID-360 position tracking for a G1 starting on a registered floor mark.

Yaw is initialized on the floor mark or supplied by calibration. The independent torso and
pelvis motions matter both when pointing the scan and when measuring speed.
Only synchronized measurements enter the fit. There is no simulator pose input.
"""

from dataclasses import dataclass, replace
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.position_icp import PositionFix, PositionICP
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import Registration
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.kitchen_workspace import TaskFrame
from dimos.robot.unitree.g1.manip_config import G1_URDF_PATH
from dimos.robot.unitree.g1.motion_reference import (
    KEYPOINT_NAMES,
    FloatArray,
    KeypointPoses,
    finite,
)


@dataclass(frozen=True)
class SurveyReading:
    root: Odometry
    lidar: PositionFix
    torso: Pose

    def registered_points(self, points: FloatArray, mount: FloatArray) -> FloatArray:
        """Register this acquisition using the scan fit and calibrated sensor orientation."""
        if points.ndim != 2 or points.shape[1] != 3 or mount.shape != (4, 4):
            raise ValueError("Expected lidar XYZ and the sensor pose in the torso frame")
        attitude = Rotation.from_quat(tuple(self.torso.orientation)).as_matrix()
        # The fix is at the emitter. Applying the translation again would move the cloud.
        result: FloatArray = points @ (attitude @ mount[:3, :3]).T + self.lidar.position
        return result

    def camera(self, mount: Registration, survey_frame: str) -> Transform:
        """Map the optical center at this acquisition using the measured waist pose."""
        if mount.frame_id != "torso_link":
            raise ValueError("Head calibration must be relative to the torso")
        sensor = self.torso + Pose(position=mount.origin_m, orientation=mount.rotation_xyzw)
        return Transform(
            frame_id=survey_frame,
            child_frame_id=mount.optical_frame,
            ts=self.root.ts,
            translation=sensor.position,
            rotation=sensor.orientation,
        )


def _sole_points() -> FloatArray:
    """Equal-radius heel and toe contact spheres in each ankle frame, right then left."""
    model = ElementTree.parse(G1_URDF_PATH)
    return np.array(
        [
            [
                np.fromstring(origin.attrib["xyz"], sep=" ")
                for origin in model.findall(f"./link[@name='{link}']/collision/origin")
            ]
            for link in KEYPOINT_NAMES[2:4]
        ]
    )


class SurveyOdometry:
    """Track a single episode using a fixed survey, calibration and floor frame."""

    def __init__(
        self,
        survey: PositionICP,
        station: TaskFrame,
        lidar_mount: FloatArray,
        frame_id: str,
        *,
        registered: bool = False,
    ) -> None:
        self._survey = survey
        self._yaw: float | None = 0.0 if registered else None
        self._frame = station
        self._frame_id = frame_id
        mount = finite(lidar_mount, (4, 4), "torso to lidar mount")
        if (
            not frame_id
            or not np.allclose(mount[3], [0, 0, 0, 1])
            or not np.allclose(mount[:3, :3].T @ mount[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(mount[:3, :3]) < 0
        ):
            raise ValueError("Expected a calibrated lidar transform and odometry frame")
        self._offset = mount[:3, 3].copy()
        self._attitude = Rotation.from_matrix(mount[:3, :3])
        self._kinematics = KeypointKinematics()
        self._sole = _sole_points()
        self._previous: tuple[float, FloatArray, FloatArray, FloatArray] | None = None
        self._velocity = np.zeros(3)

    @property
    def heading_correction_rad(self) -> float | None:
        """Constant rotation from the source IMU's yaw reference into the surveyed world."""
        return self._yaw

    def _local(self, joints: JointState) -> KeypointPoses:
        if len(set(joints.name)) != len(joints.name) or not set(G1_JOINT_NAMES).issubset(
            joints.name
        ):
            raise ValueError("Incomplete or duplicated G1 encoders")
        readings = dict(zip(joints.name, joints.position, strict=True))
        encoders = finite(
            np.array([readings[name] for name in G1_JOINT_NAMES]),
            (len(G1_JOINT_NAMES),),
            "encoders",
        )
        return self._kinematics.local(encoders)

    def keypoints(self, joints: JointState, root: Pose) -> KeypointPoses:
        """Place measured joints in the controller frame at a camera exposure."""
        return self._kinematics.to_world(
            self._local(joints),
            np.array(tuple(root.position)),
            np.array(tuple(root.orientation))[[3, 0, 1, 2]],
        )

    def observe(
        self,
        stamp: float,
        cloud: FloatArray,
        joints: JointState,
        imu: Imu,
        *,
        register_station: bool = False,
    ) -> SurveyReading:
        """Estimate pelvis in floor coordinates and torso in survey coordinates."""
        if (
            not np.isfinite([stamp, joints.ts, imu.ts]).all()
            or max(abs(joints.ts - stamp), abs(imu.ts - stamp)) > 0.001
            or not imu.frame_id
        ):
            raise ValueError("Lidar, joint and pelvis readings must be synchronized")
        # A lost scan does not make the next synchronized triplet stale.
        # Registration against the map validates this capture independently.
        if self._previous and stamp <= self._previous[0]:
            raise ValueError("Repeated or out-of-order survey update")
        local = self._local(joints)
        q = finite(np.array(tuple(imu.orientation)), (4,), "registered IMU attitude")
        if abs(np.linalg.norm(q) - 1) > 1e-3:
            raise ValueError("Expected a unit pelvis orientation")
        measured = Rotation.from_quat(q)
        waist_attitude = Rotation.from_quat(local.orientations[1], scalar_first=True)
        heading = self._yaw
        if heading is None:
            # The IMU supplies gravity but can start with arbitrary yaw. The floor
            # arrow gives a coarse direction. Fit the residual from the room and
            # lock it, avoiding a changing odometry frame during manipulation.
            if np.linalg.norm(tuple(imu.angular_velocity)) > 0.08:
                raise ValueError("Stand still on the floor mark for heading alignment")
            yaw = float(self._frame.rotation.as_euler("xyz")[2] - measured.as_euler("xyz")[2])
            initial = Rotation.from_euler("z", yaw) * measured
            chest = initial * waist_attitude
            seed = (
                self._frame.origin
                + np.array([0, 0, 0.79])
                + initial.apply(local.positions[1])
                + chest.apply(self._offset)
            )
            correction = self._survey.align_heading((chest * self._attitude).apply(cloud), seed)
            heading = float(np.arctan2(np.sin(yaw + correction), np.cos(yaw + correction)))
        orientation = Rotation.from_euler("z", heading) * measured if heading else measured
        torso = orientation * waist_attitude
        sensor = torso * self._attitude
        waist = orientation.apply(local.positions[1])
        offset = waist + torso.apply(self._offset)
        # Predict sensor motion before matching the next scan. Reusing the
        # previous lidar origin loses the basin of the local registration
        # when both the stance and the torso move. Between two captures the
        # ankle can move even while its toe is planted. Follow the same
        # physical point on the sole across both captures, including turns.
        feet = orientation.apply(local.positions[2:4])
        ankles = orientation * Rotation.from_quat(local.orientations[2:4], scalar_first=True)
        soles = feet[:, None, :] + self._sole @ ankles.as_matrix().transpose(0, 2, 1)
        contacts = soles.reshape(-1, 3)
        if self._previous is None:
            seed = self._frame.origin + np.array([0, 0, 0.79]) + offset
        else:
            _, origin, previous_feet, previous_contacts = self._previous
            support = int(np.argmin(contacts[:, 2] + previous_contacts[:, 2]))
            seed = origin + (previous_contacts[support] - contacts[support]) + offset
        # The four beams arrive interleaved. At 25 Hz keep half the 8000 rays.
        fix = self._survey.locate(sensor.apply(cloud[::2]), seed)
        if self._previous is not None:
            # Foot travel alone gives zero gain once the robot plants
            # both feet. A biased last stride would then survive the
            # complete set-down. At a new surveyed station let the
            # absolute fit converge even after the last stride. During a
            # reach the arms change the scan silhouette, so trust the
            # planted feet and weight new geometry by foot travel.
            stride = (feet[1] - feet[0]) - (previous_feet[1] - previous_feet[0])
            travel = np.linalg.norm(stride) / np.linalg.norm(feet[1] - feet[0])
            dt = stamp - self._previous[0]
            gain = -np.expm1(-travel - (dt / 0.5 if register_station else 0.0))
            position = fix.position.copy()
            position[:2] = seed[:2] + gain * (position[:2] - seed[:2])
            fix = replace(fix, position=position)
        pelvis = fix.position - offset
        if self._previous:
            dt = stamp - self._previous[0]
            speed = (pelvis - self._previous[1]) / dt
            if np.linalg.norm(speed) > 2.5:
                raise ValueError("Registered pelvis jumped between scans")
            self._velocity = 0.2 * self._velocity + 0.8 * speed
        self._yaw = heading
        self._previous = stamp, pelvis, feet, contacts
        inv = self._frame.rotation.inv()
        odometry = Odometry(
            ts=stamp,
            frame_id=self._frame_id,
            child_frame_id=imu.frame_id,
            pose=Pose(
                position=inv.apply(pelvis - self._frame.origin),
                orientation=(inv * orientation).as_quat(),
            ),
            twist=Twist(
                linear=orientation.inv().apply(self._velocity), angular=imu.angular_velocity
            ),
        )
        return SurveyReading(
            odometry, fix, Pose(position=pelvis + waist, orientation=torso.as_quat())
        )
