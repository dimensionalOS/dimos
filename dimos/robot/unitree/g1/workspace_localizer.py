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


"""Capture-time RGB-D localization for the G1 and an independently tracked load."""

from collections import Counter, deque
from pathlib import Path
import time
from typing import Any, ClassVar

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.manipulation.grasping.tote import TableFixture
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.workspace import (
    WorkspaceCalibration,
    WorkspaceEstimate,
    WorkspaceFit,
    WorkspaceVision,
    simulated_calibration,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class WorkspaceLocalizerConfig(ModuleConfig):
    simulation: bool = False
    pelvis_frame: str
    # The scene is authored directly in the survey coordinate system. On
    # hardware the same coordinates are the global workspace frame.
    world_frame: str = "workspace"
    table_fixture: Path | None = None
    calibration_file: Path | None = None
    simulation_rig: WorkspaceCalibration | None = None
    allow_unregistered_capture: bool = False

    def load(self) -> tuple[TableFixture, WorkspaceCalibration]:
        if not self.table_fixture:
            raise ValueError("Select the reviewed table fixture for this workspace")
        layout = TableFixture.model_validate_json(self.table_fixture.read_bytes())
        if layout.obstacles or not layout.delivery:
            raise ValueError("Select a reviewed two-surface crossing with an isolated load")
        if self.simulation_rig is not None:
            if (
                not self.simulation
                or self.calibration_file
                or self.simulation_rig.source != "simulation"
            ):
                raise ValueError("Use a simulation rig exclusively for simulated localization")
            rig = self.simulation_rig
        elif self.calibration_file is not None:
            fit = WorkspaceFit.model_validate_json(self.calibration_file.read_bytes())
            if issues := fit.issues():
                raise ValueError(", ".join(issues))
            rig = fit.rig
        elif self.simulation:
            rig = simulated_calibration(layout)
        else:
            raise ValueError("Hardware localization requires a measured calibration_file")
        if not self.simulation and rig.source != "measured":
            raise ValueError("Simulated calibration cannot authorize hardware localization")
        if rig.survey_sha256 != layout.survey_sha256:
            raise ValueError("Camera calibration belongs to a different survey")
        return layout, rig


class WorkspaceLocalizer(Module):
    """Match frames on capture timestamps, with no simulator, contact or control inputs.

    Async input handlers share one module event loop. Delayed video can use
    older encoder samples, but a new image never reuses a previous depth frame.
    A load occlusion does not invalidate independent pelvis observations.
    """

    dedicated_worker: ClassVar[bool] = True
    config: WorkspaceLocalizerConfig
    workspace_color: In[Image]
    workspace_depth: In[Image]
    workspace_camera_info: In[CameraInfo]
    imu: In[Imu]
    joint_state: In[JointState]
    left_motor_state: In[JointState]
    right_motor_state: In[JointState]
    odom: Out[Odometry]
    workspace_estimate: Out[WorkspaceEstimate]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._layout: TableFixture | None = None
        self._rig: WorkspaceCalibration | None = None
        if not (self.config.allow_unregistered_capture and self.config.calibration_file is None):
            self._layout, self._rig = self.config.load()
        self._vision: WorkspaceVision | None = None
        self._color: Image | None = None
        self._depth: Image | None = None
        self._imu: deque[Imu] = deque(maxlen=64)
        self._joints: deque[JointState] = deque(maxlen=64)
        self._left: deque[JointState] = deque(maxlen=12)
        self._right: deque[JointState] = deque(maxlen=12)
        self._last = 0.0
        self._root_ts = self._load_ts = 0.0
        self._seen = self._roots = self._loads = 0
        self._reason = "Waiting for registered camera info"
        self._invalid_intrinsics = False
        self._rejections: Counter[str] = Counter()
        self._missed_roots = 0
        self._longest_gap = 0.0
        self._last_rejection: str | None = None

    async def handle_workspace_camera_info(self, msg: CameraInfo) -> None:
        if self._layout is None or self._rig is None:
            self._reason = (
                "Capture only. Register the camera and load a reviewed calibration to localize"
            )
            return
        if self._invalid_intrinsics:
            return
        if not self._vision:
            try:
                self._vision = WorkspaceVision(
                    self._rig,
                    self._layout,
                    self.config.pelvis_frame,
                    msg,
                    world_frame=self.config.world_frame,
                )
            except ValueError as exc:
                self._reason = str(exc)
                return
            self._reason = "Waiting for synchronized images and body measurements"
            self._drain()
            return
        sensor = self._vision.sensor
        if sensor.info.frame_id != msg.frame_id or not sensor.intrinsics.matches(msg):
            self._invalid_intrinsics = True
            self._reason = "Camera intrinsics changed. Recheck the survey and restart"

    async def handle_workspace_color(self, msg: Image) -> None:
        if msg.ts > self._last and (not self._color or msg.ts > self._color.ts):
            self._color = msg
            self._drain()

    async def handle_workspace_depth(self, msg: Image) -> None:
        if msg.ts > self._last - 0.005 and (not self._depth or msg.ts > self._depth.ts):
            self._depth = msg
            self._drain()

    async def handle_imu(self, msg: Imu) -> None:
        self._imu.append(msg)
        self._drain()

    async def handle_joint_state(self, msg: JointState) -> None:
        self._joints.append(msg)
        self._drain()

    async def handle_left_motor_state(self, msg: JointState) -> None:
        self._left.append(msg)

    async def handle_right_motor_state(self, msg: JointState) -> None:
        self._right.append(msg)

    def _reject(self, reason: str, stamp: float, *, missing_root: bool = True) -> None:
        """Retain the cause of an outage even after the next good frame."""
        self._reason = self._last_rejection = reason
        self._rejections[reason] += 1
        if missing_root:
            self._missed_roots += 1
            if self._missed_roots == 3:
                logger.warning(
                    "Workspace camera has missed three pelvis fixes",
                    reason=reason,
                    capture=stamp,
                    last_fix=self._root_ts or None,
                )

    def _drain(self) -> None:
        color, depth = self._color, self._depth
        if (
            color is None
            or depth is None
            or self._vision is None
            or self._invalid_intrinsics
            or not self._imu
            or not self._joints
        ):
            return
        stamp = color.ts
        if abs(depth.ts - stamp) > 0.005:
            self._reason = "Missing synchronized depth or color"
            return
        if not -0.005 <= time.time() - stamp <= 0.065:
            self._reject("Expired image pair or clocks out of sync", stamp)
            self._color = self._depth = None
            return
        imu = min(self._imu, key=lambda msg: abs(msg.ts - stamp))
        joints = min(self._joints, key=lambda msg: abs(msg.ts - stamp))
        if min(imu.ts, joints.ts) < stamp - 0.012:
            self._reason = "Waiting for synchronized body measurements"
            return
        left = min(self._left, key=lambda msg: abs(msg.ts - stamp), default=None)
        right = min(self._right, key=lambda msg: abs(msg.ts - stamp), default=None)
        self._color = self._depth = None
        self._last = stamp
        self._seen += 1
        try:
            reading = self._vision.observe(color, depth, imu, joints, left, right)
        except ValueError as exc:
            self._reject(str(exc), stamp)
            return
        if time.time() - reading.ts > 0.085:
            self._reject("Detection exceeded the capture age budget", stamp)
            return
        self._reason = ", ".join(reading.rejected)
        if self._reason:
            self._reject(self._reason, stamp, missing_root=reading.odometry is None)
        if reading.odometry is not None:
            self.odom.publish(reading.odometry)
            if self._root_ts:
                self._longest_gap = max(self._longest_gap, stamp - self._root_ts)
            self._missed_roots = 0
            self._roots += 1
            self._root_ts = stamp
        if reading.load is not None:
            self.workspace_estimate.publish(reading.load)
            self._loads += 1
            self._load_ts = stamp

    @rpc
    def status(self) -> dict[str, Any]:
        now = time.time()
        return {
            "source": self._rig.source if self._rig else "unregistered",
            "survey_sha256": self._layout.survey_sha256 if self._layout else None,
            "captures": self._seen,
            "pelvis": self._roots,
            "objects": self._loads,
            "rejections": dict(self._rejections),
            "last_rejection": self._last_rejection,
            "missed_pelvis_fixes": self._missed_roots,
            "max_pelvis_gap_s": self._longest_gap,
            "pelvis_age_s": now - self._root_ts if self._root_ts else None,
            "object_age_s": now - self._load_ts if self._load_ts else None,
            "reason": self._reason or None,
        }
