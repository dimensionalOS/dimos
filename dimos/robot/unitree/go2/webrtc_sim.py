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

"""A simulated Go2 as GO2Connection presents one over WebRTC: cmd_vel in; odometry, its L1's voxel map and its front camera's JPEGs out, from one view of the world."""

import asyncio
from collections.abc import Coroutine, Mapping
from functools import cached_property
import math
import time
from typing import Any, ClassVar, cast

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModuleConfig, hardware_usd
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.messages.world_msgs.WorldAction import WorldAction
from dimos.packages.sim2.modules.l1.module import L1Voxels, SimL1Config
from dimos.packages.sim2.modules.view_sensor.module import ViewSensor
from dimos.packages.sim2.modules.view_sensor.renders import RenderQuality
from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount
from dimos.packages.sim2.modules.view_sensor.sensor_world import WorldView, rotation_matrix
from dimos.packages.sim2.protocols.drives import usd_drives
from dimos.packages.sim2.protocols.sim import (
    JointCommand,
    SimSensorConfig,
    SimulatedRobot,
    world_action,
)
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.go2.body_sim import GO2_BODY as BODY
from dimos.robot.unitree.go2.connection import _camera_info_static
from dimos.robot.unitree.go2.constants import CMD_VEL_TIMEOUT
from dimos.simulation.sensors.lidar import Raycaster
from dimos.utils.data import get_data
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()

# The servos that move its body, in the order cmd_vel's (vx, vy, wz) drives them.
SERVOS = ("x", "y", "yaw")


class Go2WebRtcSimConfig(SimSensorConfig):
    # The kinematic Go2, with the frames the real one has on tf (its front camera, its optical frame, its L1) as plain prims.
    usd: UsdModel = Field(
        default_factory=lambda: UsdModel.from_file(
            get_data("8f8c37ba2b87348bcedda9a7f85f33e5/go2_sim_usd") / "go2_kinematic.usda"
        )
    )
    # Its frames by the names the real Go2 gives them on tf.
    tf_frames_local: dict[str, str] = {
        "base_link": BODY,
        "camera_link": f"{BODY}/camera_link",
        "camera_optical": f"{BODY}/camera_link/camera_optical",
        "l1": f"{BODY}/l1",
    }
    # The frame its odometry (and so its L1's map) is in: the mount it started on holds it, and it holds base_link, on tf as a real Go2's GO2Connection puts it.
    odom_frame: str = "odom"
    # How often it reads cmd_vel into its servos and sends its odometry.
    control_rate_hz: float = 50.0
    # Its camera: the real one's lens (front_camera_720.yaml) at ``scale`` of its 1280x720.
    camera_rate_hz: float = 75.0
    camera_scale: float = 0.5
    # Its frames go out as JPEGs of this quality.
    jpeg_quality: int = 75
    # Its frames are drawn on this many views at once (each its own render process on macOS), so one draws while another is tone mapped.
    camera_views: int = 4
    # Shadows are off so the camera holds 60 fps next to a Controller on the same Mac.
    render: RenderQuality = RenderQuality(shadows=False)
    # Its L1 map goes out at 10 Hz.
    l1: SimL1Config = Field(default_factory=lambda: SimL1Config(period=0.1, stamp_tolerance=None))


class Go2WebRtcSim(ViewSensor):
    """A Go2 the world moves: cmd_vel sets the velocity its body slides and turns at (until it times out), and walls stop it."""

    config: Go2WebRtcSimConfig
    # Its L1 casts through the ray scene's Rust extension, built with the run's native code.
    casts_rays: ClassVar[bool] = True
    cmd_vel: In[Twist]
    world_actions: Out[WorldAction]
    odom: Out[Odometry]
    lidar: Out[PointCloud2]
    color_image: Out[CompressedImage]
    camera_info: Out[CameraInfo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._desired = np.zeros(3)
        self._desired_expires = 0.0

    @property
    def attach_frame(self) -> str:
        """Its odometry frame: the mount it started on holds odom, and odom holds its body."""
        return self.odom_frame_id

    @property
    def odom_frame_id(self) -> str:
        return (
            f"{self.namespace}/{self.config.odom_frame}"
            if self.namespace
            else self.config.odom_frame
        )

    @cached_property
    def _static_edges(self) -> list[Transform]:
        """The edges below its body, and the mount: odometry holds the body, so the frames its servos move go out on no edge."""
        below = f"{self.tf_frames[BODY]}/"
        mount = (self.namespace, self.attach_frame)
        return [
            t
            for t in super()._static_edges
            if t.child_frame_id.startswith(below)
            or t.frame_id == self.tf_frames[BODY]
            or (t.frame_id, t.child_frame_id) == mount
        ]

    @classmethod
    def hardware_edge_ids(
        cls, config: HardwareModuleConfig, frames: Mapping[str, str], namespace: str
    ) -> set[tuple[str, str]]:
        """The static edges below its body, the mount holding its odometry frame, and odometry -> body: odometry holds the body, so nothing above it is its parent."""
        body = frames[BODY]
        usd = hardware_usd(config.usd, config.tf_frames_local, cls.mounts)
        static = {(frames[edge.parent], frames[edge.child]) for edge in usd.static_transforms()}
        edges = {
            (parent, child)
            for parent, child in static
            if child.startswith(f"{body}/") or parent == body
        }
        odom_frame = cast("Go2WebRtcSimConfig", config).odom_frame
        odom = f"{namespace}/{odom_frame}" if namespace else odom_frame
        edges.add((odom, body))
        if config.attached_to is not None:
            edges.add((namespace, odom))
        return edges

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        return SimulatedRobot(
            self.namespace, self.config.usd, odom_frame=self.odom_frame_id, free=False
        )

    def loops(self) -> list[Coroutine[Any, Any, None]]:
        return [self._drive(), self._sense()]

    async def handle_cmd_vel(self, twist: Twist) -> None:
        desired = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        if not np.isfinite(desired).all():
            logger.warning(f"go2 sim: ignoring a non-finite cmd_vel (vx, vy, wz) = {desired}")
            return
        self._desired = desired
        self._desired_expires = time.time() + CMD_VEL_TIMEOUT

    @cached_property
    def _gains(self) -> tuple[float, ...]:
        """Each servo's damping: a velocity servo, so all its gain is on velocity."""
        drives = usd_drives(self.config.usd.usd, self.config.usd.asset_root)
        return tuple(drives[name][1] for name in SERVOS)

    @cached_property
    def _standing(self) -> NDArray[np.float64]:
        """Its body in its mount's frame at its servos' zero: where its odometry starts."""
        return usd_frame_pose(self.config.usd.usd, BODY, self.config.usd.asset_root)

    async def _drive(self) -> None:
        robot = self.namespace
        async for _ in self._world.ticks(self.config.control_rate_hz):
            stamp = time.time()
            (x, y, yaw), moving = self._servo_states(robot)
            vx, vy, wz = self._desired if stamp < self._desired_expires else np.zeros(3)
            # cmd_vel is in its body's frame; the x and y servos slide along its mount's.
            along = (
                vx * math.cos(yaw) - vy * math.sin(yaw),
                vx * math.sin(yaw) + vy * math.cos(yaw),
                wz,
            )
            command = JointCommand(
                robot, SERVOS, velocity=along, kp=(0.0,) * len(SERVOS), kd=self._gains
            )
            self.world_actions.publish(world_action(self._world, command))
            odometry = self._odometry((x, y, yaw), moving, self._world.time)
            self.odom.publish(odometry)
            # Its body on tf where the world has it, as a real Go2's GO2Connection puts its odometry.
            self.tfbuffer.publish(
                Transform.from_pose(self.tf_frames[BODY], odometry.to_pose_stamped())
            )

    def _servo_states(
        self, robot: str
    ) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        """Its x, y and yaw servos' positions, and their velocities, as the world last sent them."""
        with self._world.lock:
            names, rows = self._world.joints(robot)
        states = {
            name: (float(row[0]), float(row[1])) for name, row in zip(names, rows, strict=True)
        }
        x, y, yaw = (states.get(servo, (0.0, 0.0)) for servo in SERVOS)
        return (x[0], y[0], yaw[0]), (x[1], y[1], yaw[1])

    def _odometry(
        self,
        position: tuple[float, float, float],
        velocity: tuple[float, float, float],
        stamp: float,
    ) -> Odometry:
        """Its body's pose in its odom frame at its servos' ``position``, and its twist (in its body's frame) at their ``velocity``."""
        x, y, yaw = position
        x_rate, y_rate, yaw_rate = velocity
        # The x and y servos slide along its mount's axes; its twist is along its body's.
        forward = x_rate * math.cos(yaw) + y_rate * math.sin(yaw)
        leftward = -x_rate * math.sin(yaw) + y_rate * math.cos(yaw)
        return Odometry(
            ts=stamp,
            frame_id=self.odom_frame_id,
            child_frame_id=self.tf_frames[BODY],
            pose=Pose(
                Vector3(x, y, float(self._standing[2, 3])),
                Quaternion(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
            ),
            twist=Twist(Vector3(forward, leftward, 0.0), Vector3(0.0, 0.0, yaw_rate)),
        )

    def _site(self, frame: str) -> str:
        """A frame of its USD as the world names its prim: its namespace and its path, whatever tf calls it."""
        return f"{self.namespace}/{frame}" if self.namespace else frame

    async def _sense(self) -> None:
        config = self.config
        camera, l1 = self._site(f"{BODY}/camera_link/camera_optical"), self._site(f"{BODY}/l1")
        info = self._camera_info()
        fovy = math.degrees(2 * math.atan(info.height / 2 / info.K[4]))
        mount = SensorMount("camera", camera, "go2_front_camera", fovy)
        # The world it views is composed once the sim runs, which its first frame says.
        await self._world.ready()
        view = await asyncio.to_thread(self.open_view, mount, config.render)
        raycaster = view.raycaster(
            config.l1.geom_groups, mounted_at=l1, blind_to_robots=(self.namespace,)
        )
        # Its odometry starts on its mount, which holds its anchor.
        anchor = _matrix(*view.pose(self._site(self.config.usd.root_link)))
        from_world = np.asarray(np.linalg.inv(anchor), dtype=np.float64)
        # Each sensor on its own clock, and the camera on views of its own, so a frame being drawn never holds up the L1.
        drawers = [view.twin() for _ in range(config.camera_views)]
        try:
            filming = self.film(
                drawers,
                "go2_front_camera",
                info.width,
                info.height,
                config.camera_rate_hz,
                config.stamp_tolerance,
                lambda rgb, stamp: self._publish_frame(info, rgb, stamp),
            )
            await asyncio.gather(filming, self._map(view, raycaster, from_world))
        finally:
            for drawer in drawers:
                drawer.close()

    async def _map(
        self, view: WorldView, raycaster: Raycaster, from_world: NDArray[np.float64]
    ) -> None:
        """Its L1's voxel map, a scan each period."""
        config = self.config
        voxels = L1Voxels(config.l1)
        async for _ in self._world.ticks(1 / config.l1.period):
            # Read off the event loop, so a scan never holds up cmd_vel and odometry.
            points, stamp = await asyncio.to_thread(self._scan, view, raycaster, voxels, from_world)
            if self.on_time("lidar", stamp, config.l1.period, config.l1.stamp_tolerance):
                self.lidar.publish(PointCloud2.from_numpy(points, self.odom_frame_id, stamp))

    def _publish_frame(self, info: CameraInfo, rgb: NDArray[np.uint8], stamp: float) -> None:
        """Its camera's frame as a JPEG, with its lens."""
        self.color_image.publish(
            CompressedImage.from_image(
                Image(data=rgb, format=ImageFormat.RGB, frame_id=info.frame_id, ts=stamp),
                quality=self.config.jpeg_quality,
            )
        )
        self.camera_info.publish(info.with_ts(stamp))

    def _scan(
        self,
        view: WorldView,
        raycaster: Raycaster,
        voxels: L1Voxels,
        from_world: NDArray[np.float64],
    ) -> tuple[NDArray[np.float64], float]:
        """Its L1's map off the world as it is now, and when that was."""
        view.update(self._world)
        origin, orientation = view.pose(self._site(f"{BODY}/l1"))
        body, _ = view.pose(self._site(BODY))
        return voxels.scan(raycaster, origin, orientation, from_world, body), view.time

    def _camera_info(self) -> CameraInfo:
        """The lens it renders with: the real front camera's vertical field of view at its scaled size, centered with square pixels, no distortion."""
        real, scale = _camera_info_static(), self.config.camera_scale
        height, width = round(real.height * scale), round(real.width * scale)
        # MuJoCo renders a centered pinhole from fovy alone, so this is the lens its images have.
        focal = real.K[4] * height / real.height
        cx, cy = width / 2, height / 2
        return CameraInfo(
            height=height,
            width=width,
            distortion_model="plumb_bob",
            D=[0.0] * 5,
            K=[focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
            R=list(real.R),
            P=[focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame_id=self.tf_frames[f"{BODY}/camera_link/camera_optical"],
        )


def _matrix(position: NDArray[np.float64], orientation: NDArray[np.float64]) -> NDArray[np.float64]:
    pose = np.eye(4)
    pose[:3, :3] = rotation_matrix(orientation)
    pose[:3, 3] = position
    return pose
