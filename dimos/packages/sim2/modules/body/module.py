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


"""A simulated robot body: joint commands in as world_actions, joint states and its IMU out from world_observations, and mounts its sensors ride on."""

import asyncio
from collections.abc import AsyncIterator, Iterable, Mapping, Sequence
from functools import cached_property
import time
from typing import Any, ClassVar, cast

import numpy as np
from numpy.typing import NDArray
from pydantic import model_validator
from scipy.spatial.transform import Rotation

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModuleConfig, hardware_usd
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.packages.sim2.protocols.drives import usd_drives
from dimos.packages.sim2.protocols.sim import (
    JointCommand,
    SimHardware,
    SimulatedRobot,
    SimulatedWorldSpec,
    WorldMirror,
    world_action,
)
from dimos.packages.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.packages.sim2.protocols.world_msgs.WorldObservations import WorldObservations
from dimos.robot.assets.model import TfEdge
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.lfs import pull_model_assets
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

logger = setup_logger()

# Standard gravity in world axes (z up): an accelerometer at rest reads its negative.
_GRAVITY = np.array([0.0, 0.0, -9.81])


def imu_reading(
    pose: NDArray[np.float64],
    velocity: NDArray[np.float64],
    acceleration: NDArray[np.float64],
    imu_in_body: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """The gyro and accelerometer of an IMU at ``imu_in_body`` (4x4) on a body, from its BodyState (pose xyz+xyzw; velocity, acceleration linear then angular, world axes, no gravity)."""
    world_from_body = Rotation.from_quat(pose[3:7]).as_matrix()
    world_from_imu = world_from_body @ imu_in_body[:3, :3]
    angular_velocity, linear_acceleration = velocity[3:], acceleration[:3]
    lever = world_from_body @ imu_in_body[:3, 3]
    # A point fixed on the body: tangential and centripetal acceleration on top of the origin's.
    at_imu = (
        linear_acceleration
        + np.cross(acceleration[3:], lever)
        + np.cross(angular_velocity, np.cross(angular_velocity, lever))
    )
    gyro = world_from_imu.T @ angular_velocity
    accelerometer = world_from_imu.T @ (at_imu - _GRAVITY)
    return gyro, accelerometer


class SimBodyConfig(HardwareModuleConfig):
    # Its joints as joint_state and position_command name them (<hardware>/<joint>), in order; the USD calls each <joint>_joint.
    joint_names: tuple[str, ...]
    # Each joint's stiffness and damping, in joint_names order; None is its USD drive's.
    kp: tuple[float, ...] | None = None
    kd: tuple[float, ...] | None = None
    # The IMU's site on its root link (a prim path of its USD), or None for a body without one.
    imu_site: str | None = None
    # How often its odometry and moving joints go out on tf.
    tf_rate_hz: float = 50.0
    # The frame its odometry is in, under its namespace, which its mount holds.
    odom_frame: str = "odom"
    # None: it puts odom -> its root link on tf itself, where the world has it. A prim of its USD (its root link or one above it): a SLAM module beside it estimates odom -> that prim (as dimSLAM does the M20's top frame), and it puts the USD's edges from there down to its root link on tf.
    slam_frame: str | None = None

    @model_validator(mode="after")
    def _slam_frame_holds_the_root_link(self) -> "SimBodyConfig":
        root = self.usd.root_link
        if self.slam_frame is not None and not f"{root}/".startswith(f"{self.slam_frame}/"):
            raise ValueError(
                f"slam_frame {self.slam_frame!r} must be its root link {root!r} or a prim above it"
            )
        return self


def _slam_held_edges(edges: Iterable[TfEdge], slam_frame: str, root_link: str) -> list[TfEdge]:
    """The static ``edges`` from ``slam_frame`` (a prim at or above ``root_link``) down to ``root_link``."""
    return [
        edge
        for edge in edges
        if f"{root_link}/".startswith(f"{edge.child}/") and edge.child.startswith(f"{slam_frame}/")
    ]


class SimBody(SimHardware):
    """A body the world moves; mount it on a frame of the scene, which is where it starts.

    It drives each joint of a position_command to its target with its gains. Its mount holds its
    odometry frame, and its odometry (where its root link is, from the mount it started on) is the
    world's own pose of it, not an estimate: it publishes ``odom`` and, unless a SLAM module beside it
    estimates the body (``slam_frame``), odom -> body on tf, so its mount places it in the world's tree.
    """

    config: SimBodyConfig
    # Its joint states are what a policy balances on: they share no GIL with the physics or a sensor, which would make them late.
    dedicated_worker: ClassVar[bool] = True
    world: SimulatedWorldSpec
    position_command: In[JointState]
    joint_state: Out[JointState]
    imu: Out[Imu]
    odom: Out[Odometry]
    world_observations: In[WorldObservations]
    world_actions: Out[WorldAction]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._world = WorldMirror()
        self._pose_due = 0.0
        self._gains = self._joint_gains()
        self._mount_inverse: NDArray[np.float64] | None = None

    def _joint_gains(self) -> dict[str, tuple[float, float]]:
        """Each joint's (kp, kd): the config's, or else its USD drive's."""
        config = self.config
        names = config.joint_names
        if config.kp is None or config.kd is None:
            usd = config.usd
            drives = usd_drives(usd.usd, usd.asset_root)
            missing = [name for name in names if self.usd_joint(name) not in drives]
            if missing:
                raise ValueError(f"no kp and kd given, and the USD drives none of {missing}")
            usd_gains = [drives[self.usd_joint(name)][:2] for name in names]
        kp = config.kp if config.kp is not None else tuple(kp for kp, _ in usd_gains)
        kd = config.kd if config.kd is not None else tuple(kd for _, kd in usd_gains)
        if not len(names) == len(kp) == len(kd):
            raise ValueError(
                f"{len(names)} joints need as many kp and kd, not {len(kp)} and {len(kd)}"
            )
        return dict(zip(names, zip(kp, kd, strict=True), strict=True))

    @staticmethod
    def usd_joint(name: str) -> str:
        """The USD's name for a joint as its streams name it: g1/left_knee -> left_knee_joint."""
        return f"{name.partition('/')[2]}_joint"

    @property
    def attach_frame(self) -> str:
        """Its odometry frame: the mount it started on holds odom, and odom holds its body."""
        odom = self.config.odom_frame
        return f"{self.namespace}/{odom}" if self.namespace else odom

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """Its USD's edges but the static ones not below its root link, its mount, which holds its odometry frame, and odometry -> root link (or, with a slam_frame, the USD's edges from it down to the root link)."""
        usd = hardware_usd(config.usd, config.tf_frames_local, cls.mounts)
        root_link = config.usd.root_link
        static = usd.static_transforms()
        above = {
            (frames[edge.parent], frames[edge.child])
            for edge in static
            if not edge.child.startswith(f"{root_link}/")
        }
        top_mount = (namespace, frames[config.usd.top_frame])
        body_config = cast("SimBodyConfig", config)
        odom = f"{namespace}/{body_config.odom_frame}" if namespace else body_config.odom_frame
        held = (
            {(odom, frames[root_link])}
            if body_config.slam_frame is None
            else {
                (frames[edge.parent], frames[edge.child])
                for edge in _slam_held_edges(static, body_config.slam_frame, root_link)
            }
        )
        return (
            (super().hardware_edge_ids(config, frames, namespace) - above - {top_mount})
            | {(namespace, odom)}
            | held
        )

    @cached_property
    def body_frame(self) -> str:
        """Its root link's tf frame, which its odometry holds; worked out once, as reading the root link opens its USD."""
        return self.tf_frames[self.config.usd.root_link]

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The USD's static edges below its body (and from its slam_frame down to it), and the mount: odometry holds the body, so the prims above it go out on no other edge."""
        root_link = self.config.usd.root_link
        static = self.tf_usd.static_transforms()
        edges = [e for e in static if e.child.startswith(f"{root_link}/")]
        if self.config.slam_frame is not None:
            edges += _slam_held_edges(static, self.config.slam_frame, root_link)
        mount = (self.namespace, self.attach_frame)
        return [
            *self._usd_edges_as_namespaced_transforms(edges, None),
            *(t for t in super()._static_edges if (t.frame_id, t.child_frame_id) == mount),
        ]

    @cached_property
    def _body_on_mount(self) -> NDArray[np.float64]:
        """Where its root link stands on its mount, as a 4x4: odometry starts there, its standing height above odom."""
        usd = self.config.usd
        return usd_frame_pose(usd.usd, usd.root_link, usd.asset_root)

    @cached_property
    def _imu_in_body(self) -> NDArray[np.float64]:
        """Where its IMU site sits on its root link, the site's parent prim, as a 4x4."""
        pxr = load_pxr()
        usd = self.config.usd
        stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "a robot", usd.asset_root))
        site = stage.GetPrimAtPath(f"/{self.config.imu_site}")
        if not site.IsValid():
            raise KeyError(f"the body's USD has no IMU site at /{self.config.imu_site}")
        # Gf matrices are row-vector, so transposed.
        return np.array(pxr.UsdGeom.Xformable(site).GetLocalTransformation(), dtype=np.float64).T

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(
            self.namespace, self.config.usd, held_until_commanded=True, odom_frame=self.attach_frame
        )

    @rpc
    def start(self) -> None:
        # Before the world asks for its USD, which opens a stage of every mesh layer it references.
        pull_model_assets(self.config.usd)
        super().start()

    async def main(self) -> AsyncIterator[None]:
        imu_in_body = (
            None
            if self.config.imu_site is None
            else await asyncio.to_thread(lambda: self._imu_in_body)
        )
        # Read on every frame of the world as it comes, so no timer (which macOS lets a background process oversleep) makes a reading late.
        self._world.on_frame(lambda _: self._on_frame(imu_in_body))
        self._world.subscribe(self.world_observations, self.world.snapshot)
        yield

    async def handle_position_command(self, command: JointState) -> None:
        # Until the world shows this robot, it has no joints to command.
        if self._world.entity(self.namespace) is None:
            return
        unknown = set(command.name) - self._gains.keys()
        if unknown:
            logger.warning(
                f"{self.namespace}: a position_command for joints it has not: {sorted(unknown)}"
            )
            return
        gains = [self._gains[name] for name in command.name]
        zeros = (0.0,) * len(gains)
        self.world_actions.publish(
            world_action(
                self._world,
                JointCommand(
                    self.namespace,
                    tuple(self.usd_joint(name) for name in command.name),
                    position=tuple(command.position),
                    # A joint given a velocity (a wheel) is driven toward it through its kd.
                    velocity=tuple(command.velocity) if command.velocity else zeros,
                    effort=zeros,
                    kp=tuple(kp for kp, _ in gains),
                    kd=tuple(kd for _, kd in gains),
                ),
            )
        )

    def reported(self, state: JointState) -> JointState:
        """Its joint state as joint_state carries it: the world's own, unless a body reports a joint in other units (a jaw's opening)."""
        return state

    def _publish_reading(self, imu_in_body: NDArray[np.float64] | None) -> None:
        """Its joint states, and what its IMU reads, from the world as its latest frame has it."""
        world = self._world
        with world.lock:
            names, rows = world.joints(self.namespace)
            base = world.entity(self.namespace)
            state = None if base is None else (base.pose, base.velocity, base.acceleration)
            # The world frame's own time, as its cameras and lidars stamp theirs.
            stamp = world.time
        by_name = dict(zip(names, rows, strict=True))
        wanted = [self.usd_joint(name) for name in self.config.joint_names]
        if not all(joint in by_name for joint in wanted):
            return
        ordered = np.array([by_name[joint] for joint in wanted])
        self.joint_state.publish(
            self.reported(
                JointState(
                    ts=stamp,
                    frame_id=self.body_frame,
                    name=list(self.config.joint_names),
                    position=ordered[:, 0].tolist(),
                    velocity=ordered[:, 1].tolist(),
                    effort=ordered[:, 2].tolist(),
                )
            )
        )
        if imu_in_body is None or state is None:
            return
        pose, velocity, acceleration = state
        if pose is None or velocity is None or acceleration is None:
            return
        gyro, accelerometer = imu_reading(pose, velocity, acceleration, imu_in_body)
        # A site is no tf frame, so its reading is turned into its body's axes, the frame it is published in.
        body_from_imu = imu_in_body[:3, :3]
        x, y, z, w = pose[3:7]
        self.imu.publish(
            Imu(
                angular_velocity=Vector3(*(body_from_imu @ gyro)),
                linear_acceleration=Vector3(*(body_from_imu @ accelerometer)),
                orientation=Quaternion(x, y, z, w),
                frame_id=self.body_frame,
                ts=stamp,
            )
        )

    def _on_frame(self, imu_in_body: NDArray[np.float64] | None) -> None:
        self._publish_reading(imu_in_body)
        # Its pose goes out at tf_rate_hz of wall time, on the first frame due.
        now = time.time()
        if now >= self._pose_due:
            self._pose_due = max(self._pose_due + 1.0 / self.config.tf_rate_hz, now)
            self._publish_pose()

    def _publish_pose(self) -> None:
        """Its odometry, and its joints' edges (and, with no slam_frame, odom -> body) on tf."""
        world = self._world
        with world.lock:
            names, rows = world.joints(self.namespace)
            base = world.entity(self.namespace)
            state = None if base is None else (base.pose, base.velocity)
            stamp = world.time
        if state is None or state[0] is None or state[1] is None:
            return
        odometry = self.odometry(state[0], state[1], stamp)
        self.odom.publish(odometry)
        positions = {joint: float(row[0]) for joint, row in zip(names, rows, strict=True)}
        transforms = self.moving_transforms(positions, ts=stamp)
        if self.config.slam_frame is None:
            transforms.append(Transform.from_pose(self.body_frame, odometry.to_pose_stamped()))
        if transforms:
            self.tfbuffer.publish(*transforms)

    def odometry(
        self,
        pose: Sequence[float] | NDArray[np.float64],
        velocity: Sequence[float] | NDArray[np.float64],
        stamp: float,
    ) -> Odometry:
        """Its root link in its odom frame (the mount it started on is odom's origin) and its twist in its own frame, given its world pose (x, y, z, qx, qy, qz, qw) and velocity (linear then angular, world axes)."""
        here = Transform(
            translation=Vector3(*pose[:3]), rotation=Quaternion(*pose[3:7])
        ).to_matrix()
        if self._mount_inverse is None:
            self._mount_inverse = np.linalg.inv(here @ np.linalg.inv(self._body_on_mount))
        relative = Transform.from_matrix(self._mount_inverse @ here)
        body_from_world = here[:3, :3].T
        linear, angular = (
            body_from_world @ np.asarray(part) for part in (velocity[:3], velocity[3:6])
        )
        return Odometry(
            ts=stamp,
            frame_id=self.attach_frame,
            child_frame_id=self.body_frame,
            pose=Pose(relative.translation, relative.rotation),
            twist=Twist(Vector3(*linear), Vector3(*angular)),
        )
