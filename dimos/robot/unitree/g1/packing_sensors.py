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

"""Acquire packing observations on the normal mounted G1 sensor streams."""

import asyncio
from bisect import bisect_left
from collections import Counter, deque
from collections.abc import AsyncIterator
from contextlib import ExitStack
from dataclasses import dataclass
from pathlib import Path
import time
from typing import Any, ClassVar, TypeVar

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from dimos.autoresearch.artifact import digest
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModule, TfModuleConfig
from dimos.mapping.relocalization.position_icp import PositionICP
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.localize.pump_bottles import (
    RGBD_SYNC_TOLERANCE_S,
    PumpInventory,
    RimClearance,
)
from dimos.robot.unitree.g1.lio import OdometryHistory, g1_lidar_mount
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.onboard_workspace import simulated_head_mount
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingSite, PackingSurvey
from dimos.robot.unitree.g1.packing_artifact import resolve_scene_model
from dimos.robot.unitree.g1.survey_tracking import SurveyOdometry
from dimos.sim2.clock import SensorClock, SimulationConfigSpec
from dimos.utils.generic import high_rate_worker_gc
from dimos.utils.timeseries.inmemory import InMemoryStore


def _latest_rgbd(
    colors: deque[Image], depths: deque[Image], after: float, through: float
) -> tuple[Image, Image] | None:
    """Pair the newest pose-covered depth with its nearest registered color exposure."""
    rgb = InMemoryStore[Image]()
    rgb.save(*colors)
    for depth in reversed(depths):
        if after < depth.ts <= through:
            color = rgb.find_closest(depth.ts, RGBD_SYNC_TOLERANCE_S)
            if color is not None:
                return color, depth
    return None


@dataclass(frozen=True)
class PickupCameraInfo:
    """Registered head and measured body at one depth exposure. Pixels travel once on depth_image."""

    ts: float
    lens: CameraIntrinsics
    mount: Registration
    keypoints: KeypointPoses


@dataclass(frozen=True)
class PackingView:
    """The measured worktops and a single independent head-camera capture."""

    site: PackingSite
    observation: PumpInventory | RimClearance


Sample = TypeVar("Sample", JointState, Imu)


def _bracket(samples: deque[Sample], stamp: float) -> tuple[Sample, Sample, float]:
    i = bisect_left([s.ts for s in samples], stamp)
    if i < len(samples) and abs(samples[i].ts - stamp) < 1e-6:
        return samples[i], samples[i], 0.0
    if i == 0 or i == len(samples):
        raise ValueError("Missing measurements around lidar capture")
    a, b = samples[i - 1], samples[i]
    if not 0 < b.ts - a.ts <= 0.020 or a.frame_id != b.frame_id:
        raise ValueError("Discontinuous measurements around lidar capture")
    return a, b, (stamp - a.ts) / (b.ts - a.ts)


def _joints(samples: deque[JointState], stamp: float) -> JointState:
    a, b, weight = _bracket(samples, stamp)
    if a is b:
        return a
    if list(a.name) != list(b.name) or len(a.position) != len(b.position):
        raise ValueError("Encoder order changed during capture")
    position = (1 - weight) * np.asarray(a.position) + weight * np.asarray(b.position)
    return JointState(ts=stamp, frame_id=a.frame_id, name=list(a.name), position=position.tolist())


def _imu(samples: deque[Imu], stamp: float) -> Imu:
    a, b, weight = _bracket(samples, stamp)
    if a is b:
        return a
    quats = np.array([tuple(a.orientation), tuple(b.orientation)])
    if not np.allclose(np.linalg.norm(quats, axis=1), 1.0, atol=1e-3):
        raise ValueError("Invalid inertial attitude around lidar capture")
    orientation = Slerp([0, 1], Rotation.from_quat(quats))(weight)
    velocity = (1 - weight) * np.array(tuple(a.angular_velocity)) + weight * np.array(
        tuple(b.angular_velocity)
    )
    return Imu(
        ts=stamp,
        frame_id=a.frame_id,
        orientation=Quaternion(orientation.as_quat()),
        angular_velocity=Vector3(velocity),
    )


def _register_worktops(
    feedback: PackingFeedback, previous: float, stamp: float, points: FloatArray
) -> PackingFeedback:
    """Only submit continuous scan windows while acquiring the initial station.

    A sensor opening on a busy system can miss its next scan. Discard both
    partial windows, never bridge that gap with old points. A bad fit is
    terminal, and a successful fit stays locked for the whole episode.
    """
    survey = feedback.survey
    if not survey or not survey.pending:
        return feedback
    if stamp <= previous:
        raise ValueError("Repeated worktop scan")
    # Same capture interval as PackingSurvey. Only the initial acquisition
    # restarts. The odometry check for a lost fix runs first and still fails.
    if previous and not 0.03 <= stamp - previous <= 0.09:
        # Reset only the scan windows so the sensor keeps its loaded model.
        feedback.survey = PackingSurvey(feedback.site)
    feedback.scan(stamp, points)
    return feedback


class G1PackingSensorsConfig(TfModuleConfig):
    tf_frames_global: dict[str, str] = {"world": "world", "survey": "survey", "floor": "workspace"}
    tf_edges: list[tuple[str, str]] = [("world", "survey"), ("survey", "floor")]
    site_file: Path
    survey_file: Path
    perception_sha256: str | None = None  # scene.onnx alongside site.json
    optical_frame: str
    simulation: bool = True
    camera: Registration | None = None

    def head_mount(self) -> Registration:
        if self.simulation:
            return simulated_head_mount(self.optical_frame)
        camera = self.camera
        if (
            camera is None
            or camera.frame_id != "torso_link"
            or camera.optical_frame != self.optical_frame
        ):
            raise ValueError(f"Supply the torso_link to {self.optical_frame} head registration")
        return camera


class G1PackingSensors(TfModule):
    """Align the pelvis to the floor mark and the camera to the measured worktops.

    Lidar owns the odometry clock. Image analysis runs separately and cannot
    stall the next fix. Only requests from the active policy select a view.
    """

    dedicated_worker: ClassVar[bool] = True
    config: G1PackingSensorsConfig
    _simulation: SimulationConfigSpec | None = None
    imu: In[Imu]
    joint_state: In[JointState]
    lidar: In[PointCloud2]
    packing_capture: In[String]
    camera_info: In[CameraInfo]
    color_image: In[Image]
    depth_image: In[Image]
    odom: Out[Odometry]
    packing_view: Out[PackingView]
    pickup_camera: Out[PickupCameraInfo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sensor_clock: SensorClock | None = None
        # Module already owns an RPC loop. An invalid station must not leak it
        # while the rest of the blueprint is unwinding.
        try:
            site = PackingSite.model_validate_json(self.config.site_file.read_bytes())
            if digest(self.config.survey_file) != site.survey_sha256:
                raise ValueError("Point map differs from the selected packing survey")
            self._feedback = PackingFeedback(
                site,
                register_heights=True,
                scene_model=resolve_scene_model(
                    self.config.site_file.parent, self.config.perception_sha256
                ),
            )
            self._station = site.frame
            self._mount = self.config.head_mount()
            self._lidar_mount = g1_lidar_mount()
            self._tracker = SurveyOdometry(
                PositionICP(np.load(self.config.survey_file, allow_pickle=False).astype(float)),
                site.frame,
                self._lidar_mount,
                self.frame.floor,
            )
        except BaseException:
            super().stop()
            raise
        self._encoders: deque[JointState] = deque(maxlen=150)
        self._inertial: deque[Imu] = deque(maxlen=150)
        self._torso = OdometryHistory(maximum_gap=0.09)
        self._lens: CameraIntrinsics | None = None
        self._roots = OdometryHistory(maximum_gap=0.09)
        self._last_depth = 0.0
        self._colors: deque[Image] = deque(maxlen=5)
        self._depths: deque[Image] = deque(maxlen=5)
        self._phase: str | None = None
        self._calibration_error: str | None = None
        self._rejections: Counter[str] = Counter()
        self._fixes = self._views = 0
        self._last_scan = self._last_image = 0.0
        self._max_gap = 0.0
        self._survey_restarts = 0
        self._survey_stamp = 0.0

    @rpc
    def build(self) -> None:
        super().build()
        if self._simulation is not None:
            self._sensor_clock = SensorClock.from_world(self._simulation)

    def _reject(self, error: ValueError) -> None:
        # Some validators include measured values in the message. Keep the
        # diagnostic history bounded even on a persistently unregistered scan.
        reason = str(error)
        if reason not in self._rejections and len(self._rejections) >= 32:
            reason = "Other observation rejections"
        self._rejections[reason] += 1

    async def main(self) -> AsyncIterator[None]:
        with high_rate_worker_gc(), ExitStack() as stack:
            # Preserve bursts of 500 Hz samples for capture-time interpolation.
            loop = asyncio.get_running_loop()
            stack.callback(
                self.joint_state.subscribe(
                    lambda msg: loop.call_soon_threadsafe(self._encoders.append, msg)
                )
            )
            stack.callback(
                self.imu.subscribe(
                    lambda msg: loop.call_soon_threadsafe(self._inertial.append, msg)
                )
            )
            yield

    async def handle_lidar(self, msg: PointCloud2) -> None:
        stamp = msg.ts
        try:
            # The cloud can win the race with a different transport on startup.
            for _ in range(10):
                if (
                    self._encoders
                    and self._inertial
                    and min(self._encoders[-1].ts, self._inertial[-1].ts) >= stamp - 1e-6
                ):
                    break
                await asyncio.sleep(0.001)
            points = msg.points_f32().astype(float)
            reading = await asyncio.to_thread(
                self._tracker.observe,
                stamp,
                points,
                _joints(self._encoders, stamp),
                _imu(self._inertial, stamp),
                register_station=PackingFeedback.receiving_view(self._phase),
            )
            self.odom.publish(reading.root)
            self._roots.add(reading.root)
            # The surveyed room is authored in survey coordinates. The policy
            # works in the fixed floor-mark frame. Both are needed for display.
            self.tf.publish(
                TFMessage(
                    Transform(
                        frame_id=self.frame.world, child_frame_id=self.frame.survey, ts=stamp
                    ),
                    Transform(
                        frame_id=self.frame.survey,
                        child_frame_id=self.frame.floor,
                        ts=stamp,
                        translation=Vector3(self._station.origin),
                        rotation=Quaternion(self._station.rotation.as_quat()),
                    ),
                )
            )
            self._torso.add(Odometry(ts=stamp, pose=reading.torso))
            if self._last_scan:
                self._max_gap = max(self._max_gap, stamp - self._last_scan)
            self._last_scan = stamp
            self._fixes += 1
            self._register_depth()
            survey = self._feedback.survey
            if survey and survey.pending and self._phase == "start" and self._lens:
                feedback = await asyncio.to_thread(
                    _register_worktops,
                    self._feedback,
                    self._survey_stamp,
                    stamp,
                    reading.registered_points(points, self._lidar_mount),
                )
                if feedback.survey is not survey:
                    self._survey_restarts += 1
                self._survey_stamp = stamp
        except ValueError as exc:
            self._reject(exc)

    async def handle_camera_info(self, msg: CameraInfo) -> None:
        if self._calibration_error:
            return
        try:
            if msg.frame_id != self.config.optical_frame or (
                self._lens and not self._lens.matches(msg)
            ):
                raise ValueError("Head camera calibration changed")
            self._lens = CameraIntrinsics.from_info(msg)
        except ValueError as exc:
            self._lens = None
            self._calibration_error = str(exc)

    async def handle_color_image(self, msg: Image) -> None:
        self._colors.append(msg)

    async def handle_depth_image(self, msg: Image) -> None:
        self._depths.append(msg)
        self._register_depth()

    def _register_depth(self) -> None:
        """Join depth to bracketed measurements regardless of which stream arrived first."""
        if self._lens is None or self._calibration_error:
            return
        for image in reversed(self._depths):
            if self._last_depth < image.ts <= self._last_scan:
                self._last_depth = image.ts
                try:
                    pose = self._tracker.keypoints(
                        _joints(self._encoders, image.ts), self._roots.at(image.ts)
                    )
                except ValueError as exc:
                    self._reject(exc)
                    return
                self.pickup_camera.publish(
                    PickupCameraInfo(image.ts, self._lens, self._mount, pose)
                )
                return

    async def handle_packing_capture(self, msg: String) -> None:
        """Process one stamped RGB-D pair per request, independently of the odometry loop."""
        phase, lens, survey = msg.data, self._lens, self._feedback.survey
        if phase not in ("start", "hold", "retract", "carry", "center", "place", "rest"):
            return
        self._phase = phase
        if not (survey and survey.result and lens):
            return
        pair = _latest_rgbd(self._colors, self._depths, self._last_image, self._last_scan)
        if pair is None:
            return
        rgb, depth = pair
        self._last_image = stamp = depth.ts
        try:
            torso = self._torso.at(stamp)
            sensor = torso + Pose(
                position=self._mount.origin_m, orientation=self._mount.rotation_xyzw
            )
            camera = Transform(
                frame_id="survey",
                child_frame_id=self._mount.optical_frame,
                ts=stamp,
                translation=sensor.position,
                rotation=sensor.orientation,
            )
            observation = await asyncio.to_thread(
                self._feedback.camera,
                stamp,
                phase,
                lens,
                camera,
                rgb,
                depth,
                depth_bias_m=self._mount.depth_bias_m,
            )
            if self._calibration_error:
                return
            self.packing_view.publish(PackingView(survey.result, observation))
            self._views += 1
        except ValueError as exc:
            self._reject(exc)

    @rpc
    def packing_sensor_status(self) -> dict[str, Any]:
        """Diagnose missing views without reading any simulator state."""
        survey = self._feedback.survey
        assert survey
        return {
            "last_request": self._phase,
            "calibration_error": self._calibration_error,
            "fixes": self._fixes,
            "views": self._views,
            "worktops": survey.windows,
            "survey_restarts": self._survey_restarts,
            "survey_error": survey.failure,
            "rejections": dict(self._rejections.most_common(10)),
            "max_fix_gap": self._max_gap,
            "scan_age": (self._sensor_clock.now() if self._sensor_clock else time.time())
            - self._last_scan
            if self._last_scan
            else None,
            "sensor_clock_offset_ns": self._sensor_clock.offset_ns if self._sensor_clock else None,
            "head_registration": self._mount.model_dump(),
            "intrinsics": self._lens.model_dump() if self._lens else None,
            "calibrated": self._lens is not None,
            "color": len(self._colors),
            "depth": len(self._depths),
            "last_image": self._last_image,
        }
