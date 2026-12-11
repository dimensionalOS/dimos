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

"""Carry lidar-IMU odometry through the moving waist to the G1 pelvis.

This consumes a localizer, not simulator root motion. Only startup world
alignment may use a labelled, one-time reference pose. Covariance is not
reported by the current Point-LIO interface; no precision is inferred from it.
"""

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator
from scipy.spatial.transform import Rotation, Slerp

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.body_sim import G1_TORSO, G1BodySimConfig
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL
from dimos.sim2.livox import LivoxSimConfig

WAIST_JOINTS = ("g1/waist_yaw", "g1/waist_roll", "g1/waist_pitch")
SENSOR = "pointlio_imu"
Array = NDArray[np.float64]


def rotation(pose: Pose | PoseStamped) -> Rotation:
    q = np.array(tuple(pose.orientation), dtype=np.float64)
    if not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1) > 1e-3:
        raise ValueError("Odometry needs a finite unit quaternion")
    return Rotation.from_quat(q)


def pelvis_odometry(
    sensor: Odometry, mount: Pose | PoseStamped, mount_velocity: Twist, pelvis_frame: str
) -> Odometry:
    """Remove a moving pelvis->sensor mount from a sensor-origin pose/twist.

    Input twist is sensor-local. Mount derivatives are expressed in pelvis
    axes (PinocchioFK.frame_velocities). Output twist is pelvis-local. Keeping
    the sensor's linear velocity would invent pelvis motion during a waist bend.
    """
    world_sensor, pelvis_sensor = rotation(sensor.pose.pose), rotation(mount)
    world_pelvis = world_sensor * pelvis_sensor.inv()
    offset = np.array(tuple(mount.position))
    angular = pelvis_sensor.apply(tuple(sensor.angular_velocity)) - tuple(mount_velocity.angular)
    linear = (
        pelvis_sensor.apply(tuple(sensor.linear_velocity))
        - np.cross(angular, offset)
        - tuple(mount_velocity.linear)
    )
    position = np.array(tuple(sensor.position)) - world_pelvis.apply(offset)
    if not all(np.isfinite(v).all() for v in (position, angular, linear)):
        raise ValueError("Odometry contains nonfinite motion")
    return Odometry(
        ts=sensor.ts,
        frame_id=sensor.frame_id,
        child_frame_id=pelvis_frame,
        pose=Pose(position=position, orientation=world_pelvis.as_quat()),
        twist=Twist(linear=linear, angular=angular),
    )


def simulated_lidar_imu_mount() -> Pose:
    """Torso->IMU from the same declared USD mounts used by the simulator."""
    robot = G1BodySimConfig().usd.with_named_frames([f"{G1_TORSO}/lidar"])
    lidar = next(j for j in robot.prim_edges if j.child_link == f"{G1_TORSO}/lidar")
    sensor = LivoxSimConfig().usd
    imu = next(j for j in sensor.joints if j.child_link == f"{sensor.root_link}/imu_link")
    transform = lidar.origin() @ imu.origin()
    return Pose(
        position=transform[:3, 3], orientation=Rotation.from_matrix(transform[:3, :3]).as_quat()
    )


@dataclass(frozen=True)
class EncoderSample:
    ts: float
    q: Array
    dq: Array


class WaistHistory:
    """Capture-time interpolation; never substitute the newest waist state."""

    def __init__(self, maximum_gap: float) -> None:
        self.samples: deque[EncoderSample] = deque(maxlen=1500)
        self.maximum_gap = maximum_gap

    def add(self, msg: JointState) -> None:
        if not np.isfinite(msg.ts) or (self.samples and msg.ts <= self.samples[-1].ts):
            raise ValueError("Waist timestamps must increase")
        if len(set(msg.name)) != len(msg.name):
            raise ValueError("Joint names must be unique")
        indices = [msg.name.index(name) for name in WAIST_JOINTS]
        try:
            q = np.array([msg.position[i] for i in indices], dtype=np.float64)
            dq = np.array([msg.velocity[i] for i in indices], dtype=np.float64)
        except IndexError as exc:
            raise ValueError("Waist position and velocity must be present") from exc
        if not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError("Waist samples must be finite")
        self.samples.append(EncoderSample(msg.ts, q, dq))

    def at(self, ts: float) -> EncoderSample:
        samples = list(self.samples)
        i = bisect_left([s.ts for s in samples], ts)
        if i < len(samples) and abs(samples[i].ts - ts) < 1e-7:
            return samples[i]
        if i == 0 or i == len(samples):
            raise ValueError("Waiting for waist samples bracketing the odometry capture time")
        a, b = samples[i - 1], samples[i]
        # Epoch seconds lose sub-microsecond precision; an exactly-on-limit
        # bracket must not be rejected by floating-point subtraction alone.
        if b.ts - a.ts > self.maximum_gap + 1e-6:
            raise ValueError("Waist capture gap is too large")
        weight = (ts - a.ts) / (b.ts - a.ts)
        return EncoderSample(ts, a.q + weight * (b.q - a.q), a.dq + weight * (b.dq - a.dq))


class InitialWorldAlignment:
    """One fixed local->world transform from capture-matched reference poses.

    After initialization, reference updates are ignored. In particular a drift,
    estimator reset or world-pose jump cannot silently re-anchor the estimate.
    This does not detect or repair those events; qualification must measure them.
    """

    def __init__(self, maximum_gap: float) -> None:
        self.samples: deque[Odometry] = deque(maxlen=1500)
        self.maximum_gap = maximum_gap
        self.transform: Pose | None = None
        self.capture_time: float | None = None

    def add(self, msg: Odometry) -> None:
        if self.transform is not None:
            return
        if not np.isfinite(msg.ts) or (self.samples and msg.ts <= self.samples[-1].ts):
            raise ValueError("Alignment reference timestamps must increase")
        rotation(msg.pose.pose)
        if not np.isfinite(tuple(msg.position)).all():
            raise ValueError("Alignment reference position must be finite")
        self.samples.append(msg)

    def _reference(self, ts: float) -> Pose:
        samples = list(self.samples)
        index = bisect_left([s.ts for s in samples], ts)
        if index < len(samples) and abs(samples[index].ts - ts) < 1e-7:
            return samples[index].pose.pose
        if index == 0 or index == len(samples):
            raise ValueError("Waiting for world poses bracketing the odometry capture time")
        a, b = samples[index - 1], samples[index]
        if b.ts - a.ts > self.maximum_gap + 1e-6:
            raise ValueError("World alignment reference capture gap is too large")
        weight = (ts - a.ts) / (b.ts - a.ts)
        position = (1 - weight) * np.array(tuple(a.position)) + weight * np.array(tuple(b.position))
        orientations = Rotation.from_quat([tuple(a.orientation), tuple(b.orientation)])
        orientation = Slerp([0, 1], orientations)(weight)
        return Pose(position=position, orientation=orientation.as_quat())

    def apply(self, msg: Odometry, world_frame: str) -> Odometry:
        local_rotation = rotation(msg.pose.pose)
        if not np.isfinite(tuple(msg.position)).all():
            raise ValueError("Estimated pelvis position must be finite")
        if self.transform is None:
            reference = self._reference(msg.ts)
            world_local = rotation(reference) * local_rotation.inv()
            translation = np.array(tuple(reference.position)) - world_local.apply(
                tuple(msg.position)
            )
            self.transform = Pose(position=translation, orientation=world_local.as_quat())
            self.capture_time = msg.ts
            self.samples.clear()
        return Odometry(
            ts=msg.ts,
            frame_id=world_frame,
            child_frame_id=msg.child_frame_id,
            pose=self.transform + msg.pose.pose,
            # Re-expressing the fixed world changes neither child-local velocity
            # nor the origin at which it is measured.
            twist=Twist(linear=tuple(msg.linear_velocity), angular=tuple(msg.angular_velocity)),
        )


class G1LioConfig(ModuleConfig):
    """Explicit mount and frames; optional labelled one-time oracle alignment."""

    sensor_frame: str
    pelvis_frame: str
    odometry_frame: str
    mount_source: Literal["calibrated", "simulated_usd"] = "calibrated"
    torso_from_imu_xyz: tuple[float, float, float] | None = None
    torso_from_imu_rpy: tuple[float, float, float] | None = None
    maximum_joint_gap: float = Field(default=0.02, gt=0)
    alignment_source: Literal["none", "simulator_truth_once"] = "none"
    world_frame: str = ""
    maximum_alignment_gap: float = Field(default=0.03, gt=0)

    @model_validator(mode="after")
    def explicit_contract(self) -> "G1LioConfig":
        mount = (self.torso_from_imu_xyz, self.torso_from_imu_rpy)
        if self.mount_source == "calibrated":
            xyz, rpy = mount
            if xyz is None or rpy is None:
                raise ValueError("Calibrated mount requires torso_from_imu_xyz and rpy")
            if not np.isfinite((xyz, rpy)).all():
                raise ValueError("Calibrated mount must be finite")
        elif any(value is not None for value in mount):
            raise ValueError("simulated_usd derives its mount; do not also supply extrinsics")
        if self.alignment_source != "none" and not self.world_frame:
            raise ValueError("World alignment requires an explicit world_frame")
        return self


class G1Lio(Module):
    """Timestamp-aligned pelvis pose from Point-LIO and waist encoders.

    The default output retains the localizer's origin (not ground height).
    Optional simulator_truth_once alignment is a labelled qualification aid,
    not an estimated localization or ground-height initialization algorithm.
    No TF edge is published over the existing robot or simulator tree.
    """

    config: G1LioConfig
    lidar_odometry: In[Odometry]
    joint_state: In[JointState]
    initial_world_odometry: In[Odometry]
    pelvis_odometry: Out[Odometry]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._history = WaistHistory(self.config.maximum_joint_gap)
        self._alignment = InitialWorldAlignment(self.config.maximum_alignment_gap)
        self._fk: PinocchioFK | None = None
        self._pending: Odometry | None = None
        self._last_stamp: float | None = None
        self._reason: str | None = "Waiting for lidar odometry and waist encoders"
        self._published = 0
        self._rejected = 0

    def _kinematics(self) -> PinocchioFK:
        if self._fk is None:
            xyz, rpy = self.config.torso_from_imu_xyz, self.config.torso_from_imu_rpy
            if self.config.mount_source == "simulated_usd":
                mount = simulated_lidar_imu_mount()
                xyz = tuple(mount.position)
                rpy = tuple(rotation(mount).as_euler("xyz"))
            assert xyz is not None and rpy is not None
            model = G1_JOINT_MODEL.with_fixed_frame(
                SENSOR,
                "torso_link",
                xyz=xyz,
                rpy=rpy,
            )
            self._fk = PinocchioFK(model, WAIST_JOINTS, "pelvis", (SENSOR,))
        return self._fk

    async def handle_joint_state(self, msg: JointState) -> None:
        try:
            self._history.add(msg)
        except ValueError as exc:
            self._reason = str(exc)
            self._rejected += 1
            return
        self._drain()

    async def handle_initial_world_odometry(self, msg: Odometry) -> None:
        if self.config.alignment_source == "none" or self._alignment.transform is not None:
            return
        if (
            msg.frame_id != self.config.world_frame
            or msg.child_frame_id != self.config.pelvis_frame
        ):
            self._reason = "World alignment reference frame mismatch"
            self._rejected += 1
            return
        try:
            self._alignment.add(msg)
        except ValueError as exc:
            self._reason = str(exc)
            self._rejected += 1
            return
        self._drain()

    async def handle_lidar_odometry(self, msg: Odometry) -> None:
        if (
            msg.frame_id != self.config.odometry_frame
            or msg.child_frame_id != self.config.sensor_frame
        ):
            self._reason = "Point-LIO odometry frame mismatch"
            self._rejected += 1
            return
        if not np.isfinite(msg.ts) or (self._last_stamp is not None and msg.ts <= self._last_stamp):
            self._reason = "Point-LIO odometry capture timestamp did not increase"
            self._rejected += 1
            return
        self._last_stamp = msg.ts
        self._pending = msg
        self._drain()

    def _drain(self) -> None:
        if self._pending is None:
            return
        try:
            sample = self._history.at(self._pending.ts)
            fk = self._kinematics()
            pose = fk.frame_poses(sample.q.tolist(), (SENSOR,))[SENSOR]
            velocity = fk.frame_velocities(sample.q.tolist(), sample.dq.tolist(), (SENSOR,))[SENSOR]
            output = pelvis_odometry(self._pending, pose, velocity, self.config.pelvis_frame)
            if self.config.alignment_source != "none":
                output = self._alignment.apply(output, self.config.world_frame)
        except ValueError as exc:
            self._reason = str(exc)
            return
        self._pending = None
        self.pelvis_odometry.publish(output)
        self._published += 1
        self._reason = None

    @rpc
    def status(self) -> dict[str, Any]:
        """Report frame ownership and why an estimated pelvis pose is unavailable."""
        return {
            "source": "pointlio",
            "world_aligned": self._alignment.transform is not None,
            "alignment_source": self.config.alignment_source,
            "alignment_capture_time": self._alignment.capture_time,
            "alignment_pose": None
            if self._alignment.transform is None
            else [
                *self._alignment.transform.position,
                *self._alignment.transform.orientation,
            ],
            "frame": self.config.world_frame
            if self.config.alignment_source != "none"
            else self.config.odometry_frame,
            "pelvis_frame": self.config.pelvis_frame,
            "reason": self._reason,
            "published": self._published,
            "rejected": self._rejected,
            "last_capture_time": self._last_stamp,
        }
