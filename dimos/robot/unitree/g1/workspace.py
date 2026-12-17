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


"""Capture-aligned G1 and tote estimation in a surveyed, instrumented workcell."""

from collections import deque
from dataclasses import dataclass
from typing import Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.control.calibration.contact import ContactFit
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.manipulation.grasping.tote import PICKUP_XY, TableFixture
from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import (
    CameraIntrinsics,
    Registration,
    RegistrationFit,
)
from dimos.perception.fiducial.rgbd import DepthFiducials, TagMount, TagPose, rigid_pose
from dimos.perception.localize.support_plane import refine_level_support
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.robot.unitree.g1.kitchen_workspace import Measurement, TaskFrame
from dimos.robot.unitree.g1.manipulation import ObjectObservation
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.simulation.scenes.kitchen_living.optics import (
    BODY_TAG,
    DEFAULT_MOUNT,
    TAG_SIZE_M,
    rim_tags,
)

Vec3 = tuple[float, float, float]


class WorkspaceMounts(BaseModel):
    """Rigid offsets to the centres of upward-facing tags, in metres in each link.

    Tag X is aligned with link X. The IMU heading offset is surveyed once.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    survey_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    torso: TagMount
    load: tuple[TagMount, ...] = Field(min_length=1)
    tag_size_m: float = Field(ge=0.05, le=0.16)
    imu_yaw_rad: float
    source: Literal["simulation", "measured"]

    @property
    def marker_ids(self) -> set[int]:
        return {m.marker_id for m in (self.torso, *self.load)}

    @model_validator(mode="after")
    def check_geometry(self) -> Self:
        if len(self.marker_ids) != len(self.load) + 1 or max(self.marker_ids) >= 50:
            raise ValueError("Choose distinct IDs from the 4x4_50 dictionary")
        if np.linalg.norm(self.torso.offset_m) > 1 or any(
            np.linalg.norm(m.offset_m) > 0.3 for m in self.load
        ):
            raise ValueError("Check tag offsets in metres")
        for i, marker in enumerate(self.load):
            if any(
                np.linalg.norm(np.subtract(marker.offset_m, other.offset_m)) < self.tag_size_m
                for other in self.load[:i]
            ):
                raise ValueError("The printed tags on the load overlap")
        return self


class WorkspaceCalibration(WorkspaceMounts):
    """Fitted camera and per-jaw conversion of signed shaft torque to normal force."""

    camera: Registration
    intrinsics: CameraIntrinsics | None = None
    pad_n_per_nm: tuple[float, float]
    effort_zero_nm: tuple[float, float]

    @model_validator(mode="after")
    def check_calibration(self) -> Self:
        if self.camera.frame_id != "workspace":
            raise ValueError("Camera calibration must resolve into the surveyed workspace")
        if min(self.pad_n_per_nm) <= 0 or max(self.pad_n_per_nm) > 200:
            raise ValueError("Invalid measured motor scale")
        return self


class WorkspaceFit(BaseModel):
    """Sensor and load calibration with separate held-out checks, before any body command."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    evidence_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    registration: RegistrationFit
    contact: ContactFit
    rig: WorkspaceCalibration

    def issues(self) -> list[str]:
        issues = []
        if self.rig.source == "measured" and self.rig.intrinsics is None:
            issues.append("Record the camera intrinsics at calibration")
        if (
            self.rig.camera != self.registration.camera
            or self.registration.fit_rms_m > 0.002
            or max(map(abs, self.registration.validation_errors_m)) > 0.003
        ):
            issues.append("Camera registration exceeds the support tolerance")
        fit = self.contact
        if (
            fit.validation_mass_rmse_kg > 0.02
            or fit.validation_drag_rmse_n > 0.5
            or set(fit.jaws) != {"left", "right"}
            or any(
                fit.jaws[key].validation_rmse_n > 0.5
                or fit.jaws[key].n_per_nm != self.rig.pad_n_per_nm[i]
                or fit.jaws[key].zero_nm != self.rig.effort_zero_nm[i]
                for i, key in enumerate(("left", "right"))
            )
        ):
            issues.append("Load, friction or gripper calibration failed its bench check")
        return issues


def simulated_calibration(layout: TableFixture) -> WorkspaceCalibration:
    """Nominal surveyed mount and manufacturer gearing for the simulated rig only."""
    gain = 1 / (2 * Dex1Calibration().meters_per_radian)
    return WorkspaceCalibration(
        survey_sha256=layout.survey_sha256,
        torso=BODY_TAG,
        load=rim_tags(layout.tote_m[2]),
        tag_size_m=TAG_SIZE_M,
        imu_yaw_rad=0,
        pad_n_per_nm=(gain, gain),
        effort_zero_nm=(0, 0),
        source="simulation",
        camera=DEFAULT_MOUNT,
    )


class WorkspaceEstimate(BaseModel):
    """One identified rim in the surveyed frame, with explicit estimated evidence.

    No contact packets or solver forces are accepted. Stationary visual
    support is distinct from a measured normal force.
    """

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    ts: float
    frame_id: str = Field(default="workspace", min_length=1)
    position_m: Vec3
    orientation_xyzw: tuple[float, float, float, float]
    velocity_m_s: Vec3
    angular_speed_rad_s: float = Field(ge=0)
    grip_n: tuple[float, float]
    jaws_open: bool
    clearance_m: float
    support: Literal["resting", "clear", "unknown"]
    layout: TableFixture

    @property
    def target(self) -> str:
        return self.layout.roles.item if self.layout.roles else "tote_sand"

    @model_validator(mode="after")
    def valid(self) -> Self:
        if abs(np.linalg.norm(self.orientation_xyzw) - 1) > 0.001 or min(self.grip_n) < 0:
            raise ValueError("Invalid tracked orientation or grip")
        return self

    def measurement(self, captured_at: float) -> Measurement:
        x, y, z, w = self.orientation_xyzw
        return Measurement(
            observation=ObjectObservation(
                time=captured_at,
                object_position=self.position_m,
                object_orientation=(w, x, y, z),
                finger_forces=self.grip_n,
                support_force=None,
                clearance=self.clearance_m,
                jaws_open=self.jaws_open,
                visual_support=self.support,
            ),
            # Aggregate estimate at the four pads for the grip monitor.
            # The observation has no full-body force measurement.
            robot_force=2 * sum(self.grip_n),
            velocity=self.velocity_m_s,
            spin=self.angular_speed_rad_s,
            frame=TaskFrame(np.zeros(3), Rotation.identity()),
            # This binding requires a reviewed, isolated load. Clutter bounds
            # from that review are still enforced by the same surface checks.
            neighbors=(),
            table_fixture=self.layout,
            surface=self.layout.support(self.position_m),
        )


@dataclass(frozen=True)
class WorkspaceReading:
    ts: float
    odometry: Odometry | None
    load: WorkspaceEstimate | None
    rejected: tuple[str, ...]


def _jaw_load(motor: JointState, side: str, scale: float, zero: float) -> float:
    if (
        list(motor.name) != [f"{side}_dex1/motor"]
        or any(len(field) != 1 for field in (motor.position, motor.velocity, motor.effort))
        or not np.isfinite([motor.position[0], motor.velocity[0], motor.effort[0]]).all()
    ):
        raise ValueError(f"Invalid {side} Dex1 feedback")
    # Closing against the hard stop or driving an empty moving jaw is
    # insufficient evidence of capture. Require a blocked opening and effort.
    calibration = Dex1Calibration()
    opening = motor.position[0] - calibration.command_closed_rad
    if opening < 0.013 or opening > 0.65 or abs(motor.velocity[0]) > 1.8:
        return 0.0
    return max(0.0, (zero - float(motor.effort[0])) * scale)


class LoadEvidence:
    """Combine measured base-centred load poses with synchronized Dex1 effort."""

    def __init__(
        self,
        layout: TableFixture,
        world_frame: str,
        pad_n_per_nm: tuple[float, float],
        effort_zero_nm: tuple[float, float],
    ) -> None:
        self.layout = layout
        self.world_frame = world_frame
        self.pad_n_per_nm = pad_n_per_nm
        self.effort_zero_nm = effort_zero_nm
        self._load: deque[tuple[float, FloatArray, Rotation]] = deque(maxlen=32)

    def observe_load(
        self,
        stamp: float,
        pos: FloatArray,
        orientation: Rotation,
        left: JointState,
        right: JointState,
        *,
        surface_height: float | None = None,
    ) -> WorkspaceEstimate:
        if (
            not np.isfinite([left.ts, right.ts, stamp]).all()
            or max(abs(left.ts - stamp), abs(right.ts - stamp)) > 0.025
        ):
            raise ValueError("Dex1 effort and optical capture are out of sync")
        grip = (
            _jaw_load(left, "left", self.pad_n_per_nm[0], self.effort_zero_nm[0]),
            _jaw_load(right, "right", self.pad_n_per_nm[1], self.effort_zero_nm[1]),
        )
        jaws_open = all(
            motor.position[0] >= Dex1Calibration().opening_position(0.90)
            and abs(motor.velocity[0]) <= 0.5
            for motor in (left, right)
        )
        if self._load:
            dt = stamp - self._load[-1][0]
            if dt <= 0:
                raise ValueError("Out-of-order tote capture")
            if dt > 0.041:
                self._load.clear()
            elif np.linalg.norm(pos - self._load[-1][1]) > 0.008 + 2 * dt:
                raise ValueError("Tote track jumped")
        self._load.append((stamp, pos, orientation))
        # A two-frame difference amplifies depth and corner noise. While in
        # contact, estimate rates over 160 ms to follow lowering. At a
        # visible worktop with unloaded jaws the same 320 ms window as
        # release resolves millimetre-scale localization jitter before pick.
        # Pose, grip and positive clearance stay instantaneous.
        unloaded = surface_height is not None and 2 * sum(grip) <= 0.5
        window = 0.32 if jaws_open or unloaded else 0.16
        while stamp - self._load[0][0] > window + 1e-6:
            self._load.popleft()
        duration = stamp - self._load[0][0]
        velocity = np.zeros(3)
        spin = 0.0
        if duration:
            times = np.array([ts - stamp for ts, _, _ in self._load])
            times -= times.mean()
            slope = times / (times @ times)
            velocity = slope @ np.array([p for _, p, _ in self._load])
            rotations = Rotation.concatenate([r for _, _, r in self._load])
            spin = float(np.linalg.norm(slope @ (orientation.inv() * rotations).as_rotvec()))
        surface = self.layout.support(tuple(pos))
        zx, zy, zz = orientation.as_matrix()[2]
        length, width, height = self.layout.tote_m
        low = pos[2] - (abs(zx) * length + abs(zy) * width) / 2 + min(0.0, zz) * height
        datum = surface.height if surface else self.layout.surface.height
        if surface_height is not None:
            if (
                surface is None
                or not np.isfinite(surface_height)
                or abs(surface_height - datum) > 0.015
            ):
                raise ValueError("Measured plane outside the surveyed worktop")
            datum = surface_height
        clearance = float(low - datum)
        if jaws_open and surface and clearance < 0 and pos[2] >= datum - 0.003:
            # A noisy plane normal on an 80 mm patch can put a corner
            # *inside* the table even when the centre is above it. Estimate
            # penetration from the median plane of the last 100 ms. Never
            # filter away positive clearance, a missing frame or a new lift.
            recent = [(p[2], r.as_matrix()[2]) for ts, p, r in self._load if stamp - ts <= 0.100001]
            if len(recent) >= 3:
                z = float(np.median([height for height, _ in recent]))
                nx, ny, nz = np.median([normal for _, normal in recent], axis=0)
                clearance = float(
                    z - datum - (abs(nx) * length + abs(ny) * width) / 2 + min(0.0, nz) * height
                )
        support: Literal["resting", "clear", "unknown"] = "unknown"
        if clearance > 0.005:
            support = "clear"
        elif (
            surface
            and abs(clearance) <= 0.003
            and duration >= 0.055
            and abs(velocity[2]) < 0.02
            and zz > 0.99
        ):
            support = "resting"
        return WorkspaceEstimate(
            ts=stamp,
            frame_id=self.world_frame,
            position_m=tuple(pos),
            orientation_xyzw=tuple(orientation.as_quat()),
            velocity_m_s=(float(velocity[0]), float(velocity[1]), float(velocity[2])),
            angular_speed_rad_s=spin,
            grip_n=grip,
            jaws_open=jaws_open,
            clearance_m=clearance,
            support=support,
            layout=self.layout,
        )


class WorkspaceTracker(LoadEvidence):
    """Same sensor-only update for the live module and stepped evaluation."""

    def __init__(
        self,
        calibration: WorkspaceCalibration,
        layout: TableFixture,
        pelvis_frame: str,
        *,
        world_frame: str = "workspace",
    ) -> None:
        if layout.survey_sha256 != calibration.survey_sha256:
            raise ValueError("Camera and tag calibration belong to another survey")
        self.rig = calibration
        super().__init__(layout, world_frame, calibration.pad_n_per_nm, calibration.effort_zero_nm)
        self.pelvis_frame = pelvis_frame
        self.fk = KeypointKinematics()
        self._pelvis: deque[tuple[float, FloatArray]] = deque(maxlen=3)
        self._yaw = Rotation.from_euler("z", calibration.imu_yaw_rad)

    def body_measurements(
        self, marker: TagPose, imu: Imu, joints: JointState
    ) -> tuple[Rotation, KeypointPoses]:
        """Return the raw IMU attitude and encoder FK at the torso exposure."""
        if (
            imu.frame_id != self.pelvis_frame
            or not np.isfinite([marker.ts, imu.ts, joints.ts]).all()
            or max(abs(marker.ts - imu.ts), abs(marker.ts - joints.ts)) > 0.012
            or len(joints.name) != len(joints.position)
            or len(set(joints.name)) != len(joints.name)
        ):
            raise ValueError("Need synchronized pelvis IMU and joint encoders")
        readings = dict(zip(joints.name, joints.position, strict=True))
        if not set(G1_JOINT_NAMES).issubset(readings):
            raise ValueError("Incomplete G1 encoder set")
        q = np.array([readings[key] for key in G1_JOINT_NAMES])
        orientation = np.array(tuple(imu.orientation))
        if (
            not np.isfinite([*orientation, *imu.angular_velocity, *q]).all()
            or abs(np.linalg.norm(orientation) - 1) > 0.001
        ):
            raise ValueError("Invalid pelvis or joint measurement")
        return Rotation.from_quat(orientation), self.fk.local(q)

    def pelvis(self, marker: TagPose, imu: Imu, joints: JointState) -> Odometry:
        attitude, local = self.body_measurements(marker, imu, joints)
        body = self._yaw * attitude
        torso = body * Rotation.from_quat(local.orientations[1], scalar_first=True)
        if (marker.rotation.inv() * torso).magnitude() > 0.12:
            raise ValueError("Optical torso orientation disagrees with waist encoders and IMU")
        position = (
            marker.position_m
            - torso.apply(self.rig.torso.offset_m)
            - body.apply(local.positions[1])
        )
        velocity = np.zeros(3)
        if self._pelvis:
            ts, previous = self._pelvis[-1]
            dt = marker.ts - ts
            if dt > 0.15:
                # The control task independently latches an expired root.
                # Resume monitoring only after two new consistent captures.
                self._pelvis.clear()
                self._pelvis.append((marker.ts, position))
                raise ValueError("Reacquiring pelvis after a gap. Waiting for a second capture")
            if dt <= 0 or np.linalg.norm(position - previous) > 0.01 + 2.0 * dt:
                raise ValueError("Lost pelvis track or discontinuous position")
            velocity = (position - previous) / dt
        self._pelvis.append((marker.ts, position))
        return Odometry(
            ts=marker.ts,
            frame_id=self.world_frame,
            child_frame_id=self.pelvis_frame,
            pose=Pose(position=position, orientation=body.as_quat()),
            twist=Twist(linear=body.inv().apply(velocity), angular=imu.angular_velocity),
        )

    def object(self, marker: TagPose, left: JointState, right: JointState) -> WorkspaceEstimate:
        return self.observe_load(marker.ts, marker.position_m, marker.rotation, left, right)


class WorkspaceVision:
    """Keep localizing during an object occlusion. Never infer a missing reading from the scene."""

    def __init__(
        self,
        calibration: WorkspaceCalibration,
        layout: TableFixture,
        pelvis_frame: str,
        info: CameraInfo,
        *,
        world_frame: str = "workspace",
    ) -> None:
        self.tracker = WorkspaceTracker(calibration, layout, pelvis_frame, world_frame=world_frame)
        if calibration.intrinsics and not calibration.intrinsics.matches(info):
            raise ValueError("Camera intrinsics disagree with the workspace calibration")
        if not layout.delivery or layout.obstacles:
            raise ValueError("Review both worktops and isolate the load before tracking")
        self._tag_groups = (
            frozenset((calibration.torso.marker_id,)),
            frozenset(tag.marker_id for tag in calibration.load),
        )
        self._survey = layout
        self._checked_at: float | None = None
        self._moved = False
        self.sensor = DepthFiducials(
            info,
            calibration.camera.transform(),
            calibration.tag_size_m,
            depth_bias_m=calibration.camera.depth_bias_m,
        )

    def _check_supports(self, depth: Image) -> None:
        """Fix the two depths once. A changed plane invalidates the run instead of moving a goal."""
        if self._moved:
            raise ValueError("Support moved during tracking. Recheck the survey")
        if self._checked_at is not None and 0 <= depth.ts - self._checked_at < 0.25:
            return
        delivery = self._survey.delivery
        assert delivery is not None
        points = self.sensor.backdrop(depth)

        def height(surface: WorkSurface, center: tuple[float, float]) -> float:
            # Keep away from the mapped edge and the rest of the counter.
            x, y = points[:, :2].T
            near = (
                (x > max(surface.x[0] + 0.03, center[0] - 0.45))
                & (x < min(surface.x[1] - 0.03, center[0] + 0.45))
                & (y > max(surface.y[0] + 0.03, center[1] - 0.45))
                & (y < min(surface.y[1] - 0.03, center[1] + 0.45))
            )
            return -refine_level_support(points[near], surface.height).coefficients[3]

        source = height(self._survey.surface, PICKUP_XY)
        destination = height(delivery.surface, delivery.landing_xy_m)
        current = self.tracker.layout
        if self._checked_at is None:
            self.tracker.layout = self._survey.at_heights(source, destination)
        elif (
            not current.delivery
            or abs(current.delivery.height_m - destination) > 0.003
            or abs(current.surface.height - source) > 0.003
        ):
            self._moved = True
            raise ValueError("Support moved during tracking. Recheck the survey")
        self._checked_at = depth.ts

    def observe(
        self,
        color: Image,
        depth: Image,
        imu: Imu,
        joints: JointState,
        left: JointState | None,
        right: JointState | None,
    ) -> WorkspaceReading:
        rig = self.tracker.rig
        tags = self.sensor.measure(color, depth, groups=self._tag_groups)
        errors: list[str] = []
        pelvis = None
        load = None
        if rig.torso.marker_id not in tags:
            errors.append("No torso tag")
        else:
            try:
                pelvis = self.tracker.pelvis(tags[rig.torso.marker_id], imu, joints)
            except ValueError as exc:
                errors.append(str(exc))
        if left is None or right is None:
            errors.append("No matched Dex1 motor feedback")
        else:
            try:
                observed = rigid_pose(tags, rig.load, rig.tag_size_m)
                if observed is None:
                    raise ValueError("No load tag")
                self._check_supports(depth)
                load = self.tracker.object(observed, left, right)
            except ValueError as exc:
                errors.append(str(exc))
        return WorkspaceReading(color.ts, pelvis, load, tuple(errors))
