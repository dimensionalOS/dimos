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


"""Measure a reviewed load from the G1 head camera, estimated pelvis and joint encoders."""

from collections import Counter, deque
from pathlib import Path
import time
from typing import Any, ClassVar

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.manipulation.grasping.tote import TableFixture
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.localize.rim import RimTracker
from dimos.robot.unitree.g1.body_sim import G1_CAMERA, G1BodySimConfig
from dimos.robot.unitree.g1.kitchen_workspace import MAX_AGE
from dimos.robot.unitree.g1.lio import (
    WAIST_JOINTS,
    OdometryHistory,
    WaistHistory,
    simulated_pelvis_imu_offset,
)
from dimos.robot.unitree.g1.manip_config import G1_MANIPULATION_MODEL
from dimos.robot.unitree.g1.root_pose import ImuHistory, predict_root, validate_root
from dimos.robot.unitree.g1.workspace import LoadEvidence, WorkspaceEstimate
from dimos.sim2.camera import SimCameraConfig
from dimos.sim2.clock import SensorClock
from dimos.sim2.devices import simulation_sensor_clock
from dimos.sim2.sensors.camera.config import CameraConfig

HEAD_RGBD = CameraConfig(
    frame_id="camera_optical",
    hz=30,
    # A shared wrist render can miss the 33 ms frame period. Preserve
    # that exposure if it still leaves 40 ms for detection and delivery.
    # The consumer enforces the original 100 ms capture deadline.
    stamp_tolerance=0.060,
    width=640,
    height=480,
    fx=415.6921938,
    fy=415.6921938,
    cx=320,
    cy=240,
    min_depth_m=0.1,
    max_depth_m=5,
)


def simulated_head_mount(optical_frame: str) -> Registration:
    """Compose the torso socket and optical site declared by the two simulation devices."""
    body = G1BodySimConfig().usd.with_named_frames([G1_CAMERA])
    socket = next(j for j in body.prim_edges if j.child_link == G1_CAMERA)
    head = SimCameraConfig()
    site = head.tf_frames_local["camera_optical"]
    optical = next(j for j in head.usd.with_named_frames([site]).prim_edges if j.child_link == site)
    pose = socket.origin() @ optical.origin()
    return Registration(
        frame_id="torso_link",
        depth_bias_m=0.0,
        optical_frame=optical_frame,
        origin_m=tuple(pose[:3, 3]),
        rotation_xyzw=tuple(Rotation.from_matrix(pose[:3, :3]).as_quat()),
    )


class OnboardWorkspaceConfig(ModuleConfig):
    table_fixture: Path
    pelvis_frame: str
    optical_frame: str
    world_frame: str
    simulation: bool = False
    camera: Registration | None = None
    pad_n_per_nm: tuple[float, float] | None = None
    effort_zero_nm: tuple[float, float] | None = None


class OnboardWorkspace(Module):
    """Estimate a rimmed load independently of localization, with bounded capture-time joins."""

    dedicated_worker: ClassVar[bool] = True
    config: OnboardWorkspaceConfig
    camera_info: In[CameraInfo]
    depth_image: In[Image]
    imu: In[Imu]
    odom: In[Odometry]
    joint_state: In[JointState]
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    workspace_estimate: Out[WorkspaceEstimate]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        cfg = self.config
        layout = TableFixture.model_validate_json(cfg.table_fixture.read_bytes())
        self._sensor_clock: SensorClock | None = None
        if layout.obstacles or not layout.delivery:
            raise ValueError("This transfer requires a cleared worktop and a reviewed destination")
        self._surfaces = (layout.surface, layout.delivery.surface)
        scales, zeros = cfg.pad_n_per_nm, cfg.effort_zero_nm
        if cfg.simulation:
            gain = 1 / (2 * Dex1Calibration().meters_per_radian)
            scales, zeros = (gain, gain), (0.0, 0.0)
        if (
            scales is None
            or zeros is None
            or not np.isfinite((scales, zeros)).all()
            or min(scales) <= 0
        ):
            raise ValueError("Supply the two calibrated Dex1 transmission gains and effort offsets")
        self._load = LoadEvidence(layout, cfg.world_frame, scales, zeros)
        self._fk: PinocchioFK | None = None
        self._tracker: RimTracker | None = None
        self._roots = OdometryHistory(0.065)
        self._gyro = ImuHistory()
        self._lever = simulated_pelvis_imu_offset() if cfg.simulation else None
        self._waist = WaistHistory(0.025)
        self._left: deque[JointState] = deque(maxlen=32)
        self._right: deque[JointState] = deque(maxlen=32)
        self._pending: deque[Image] = deque()
        self._reason: str | None = "Waiting for head camera calibration"
        self._rejections: Counter[str] = Counter()
        self._received = 0
        self._published = 0
        self._last_depth = 0.0
        self._last_stamp = 0.0
        self._longest_gap = 0.0
        self._last_age = 0.0
        self._inertial_bridges = 0
        self._changed = False

    @rpc
    def on_system_modules(self, modules: list[Any]) -> None:
        if self.config.simulation:
            self._sensor_clock = simulation_sensor_clock(modules)

    def _sensor_time(self) -> float:
        return self._sensor_clock.now() if self._sensor_clock else time.time()

    def _reject(self, reason: str) -> None:
        self._reason = reason
        self._rejections[reason] += 1

    async def handle_camera_info(self, msg: CameraInfo) -> None:
        if self._changed:
            return
        if msg.frame_id != self.config.optical_frame:
            self._reject("Unexpected optical frame")
            return
        try:
            if self._tracker is not None:
                if not self._tracker.lens.matches(msg):
                    self._changed = True
                    self._pending.clear()
                    self._reject("Intrinsics changed. Restart and recalibrate")
                return
            lens = CameraIntrinsics.from_info(msg)
            mount = self.config.camera
            if self.config.simulation:
                mount = simulated_head_mount(msg.frame_id)
            if (
                mount is None
                or mount.frame_id != "torso_link"
                or mount.optical_frame != msg.frame_id
            ):
                raise ValueError("Supply the measured torso to optical frame transform")
            target = "head_optical"
            model = G1_MANIPULATION_MODEL.with_fixed_frame(
                target,
                "torso_link",
                xyz=mount.origin_m,
                rpy=tuple(Rotation.from_quat(mount.rotation_xyzw).as_euler("xyz")),
            )
            self._fk = PinocchioFK(model, WAIST_JOINTS, "pelvis", (target,))
            self._tracker = RimTracker(
                lens, self._load.layout.tote_m, self._surfaces, depth_bias_m=mount.depth_bias_m
            )
            self._reason = "Waiting for premap alignment and fresh measured joints"
        except ValueError as exc:
            self._reject(str(exc))

    async def handle_joint_state(self, msg: JointState) -> None:
        try:
            self._waist.add(msg)
            if self._pending:
                self._drain()
        except ValueError as exc:
            self._reject(str(exc))

    async def handle_left_motor_state(self, msg: JointState) -> None:
        self._left.append(msg)

    async def handle_right_motor_state(self, msg: JointState) -> None:
        self._right.append(msg)

    async def handle_imu(self, msg: Imu) -> None:
        try:
            self._gyro.add(msg)
        except ValueError as exc:
            self._reject(str(exc))
            return
        if self._pending:
            self._drain()

    async def handle_odom(self, msg: Odometry) -> None:
        if (
            msg.frame_id != self.config.world_frame
            or msg.child_frame_id != self.config.pelvis_frame
        ):
            self._reject("Expected registered pelvis in the surveyed map")
            return
        try:
            validate_root(msg)
            self._roots.add(msg)
        except ValueError as exc:
            self._reject(str(exc))
            return
        self._drain()

    async def handle_depth_image(self, msg: Image) -> None:
        self._received += 1
        if self._changed or self._tracker is None:
            return
        if (
            not np.isfinite(msg.ts)
            or msg.ts <= self._last_depth
            or msg.frame_id != self.config.optical_frame
        ):
            self._reject("Invalid depth capture or frame")
            return
        self._last_depth = msg.ts
        if not self._roots.samples:
            return
        if len(self._pending) >= 4:
            self._pending.popleft()
            self._reject("Depth queue overrun")
        self._pending.append(msg)
        self._drain()

    def _drain(self) -> None:
        # The next 20 Hz lidar scan may arrive too late for a 30 Hz image.
        # Wait only for measurements at the image stamp. Never restamp a fix.
        while self._pending and self._roots.samples:
            image = self._pending[0]
            if not -0.005 <= self._sensor_time() - image.ts < 0.09:
                self._pending.popleft()
                self._reject("Depth capture expired or clocks out of sync")
                continue
            if not self._waist.samples or self._waist.samples[-1].ts < image.ts - 1e-7:
                return
            try:
                root = self._camera_root(image.ts)
            except ValueError as exc:
                # Missing gyro coverage prevents a prediction. A delayed LiDAR
                # fix may still bracket this exposure, within its original budget.
                if self._roots.samples[-1].ts < image.ts:
                    self._reason = str(exc)
                    return
                self._pending.popleft()
                self._reject(str(exc))
                continue
            self._pending.popleft()
            try:
                estimate = self._measure(image, root)
            except ValueError as exc:
                self._reject(str(exc))
                continue
            age = self._sensor_time() - image.ts
            if age > 0.095:
                self._reject("Load estimate exceeded the capture age budget")
                continue
            self.workspace_estimate.publish(estimate)
            self._published += 1
            if self._last_stamp:
                self._longest_gap = max(self._longest_gap, image.ts - self._last_stamp)
            self._last_stamp = image.ts
            self._last_age = age
            self._reason = None

    def _camera_root(self, stamp: float) -> Pose:
        current = self._roots.samples[-1]
        if stamp <= current.ts:
            try:
                return self._roots.at(stamp)
            except ValueError:
                # If a later scan arrived while waiting for waist feedback,
                # use the same causal IMU window as for an in-order exposure.
                prior = next((fix for fix in reversed(self._roots.samples) if fix.ts < stamp), None)
                if self._lever is None or prior is None:
                    raise
                current = prior
        elapsed = stamp - current.ts
        if self._lever is None:
            # No calibrated accelerometer transform. Keep the original
            # one-scan limit on velocity-only prediction.
            if elapsed > self._roots.maximum_gap:
                raise ValueError("No recent LiDAR fix at depth capture")
            delta = self._gyro.rotation(current.ts, stamp)
            position, orientation = predict_root(current, stamp, delta)
        else:
            # Only simulation supplies the measured IMU lever arm today.
            # Reconstruct the *exposure*, never publish a new LiDAR fix.
            position, _, orientation = self._gyro.propagate(
                current, stamp, self._lever, max_age=MAX_AGE
            )
            if elapsed > self._roots.maximum_gap:
                # Require consistent short-term translation during a missing
                # scan. A rapid acceleration must wait for a measured fix.
                steady, _ = predict_root(current, stamp, Rotation.identity())
                if np.linalg.norm(position - steady) > 0.01:
                    raise ValueError("Inertial bridge disagrees with pelvis velocity by over 10 mm")
                self._inertial_bridges += 1
        return Pose(position=position, orientation=orientation.as_quat())

    def _measure(self, image: Image, root: Pose) -> WorkspaceEstimate:
        assert self._fk is not None and self._tracker is not None
        stamp = image.ts
        if not self._left or not self._right:
            raise ValueError("Waiting for both grippers")
        left = min(self._left, key=lambda m: abs(m.ts - stamp))
        right = min(self._right, key=lambda m: abs(m.ts - stamp))
        waist = self._waist.at(stamp)
        local = self._fk.frame_poses(waist.q.tolist(), ("head_optical",))["head_optical"]
        pose = root + local
        camera = Transform(
            ts=stamp,
            frame_id=self.config.world_frame,
            child_frame_id=image.frame_id,
            translation=pose.position,
            rotation=pose.orientation,
        )
        load, datum = self._tracker.observe(image, camera)
        return self._load.observe_load(
            stamp,
            np.array(tuple(load.translation)),
            Rotation.from_quat(tuple(load.rotation)),
            left,
            right,
            surface_height=datum,
        )

    @rpc
    def status(self) -> dict[str, Any]:
        """Diagnose missing map alignment, image registration and load evidence."""
        return {
            "source": "head_depth",
            "survey_sha256": self._load.layout.survey_sha256,
            "reason": self._reason,
            "rejections": dict(self._rejections),
            "seen": self._received,
            "loads": self._published,
            "inertial_bridges": self._inertial_bridges,
            "max_gap_s": self._longest_gap,
            "last_processing_age_s": self._last_age,
            "last_load_age_s": self._sensor_time() - self._last_stamp if self._last_stamp else None,
        }
