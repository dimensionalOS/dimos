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

"""A simulated Go2 as GO2Connection presents one over WebRTC: cmd_vel in, odometry out, and mounts for its front camera (Go2FrontCameraSim, the native sim camera with the real one's lens) and its L1 (SimL1), beside it in a blueprint."""

import asyncio
from collections.abc import AsyncIterator, Mapping
from functools import cached_property
import math
import time
from typing import Any, cast

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import HardwareModuleConfig, Mounts, hardware_usd
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.packages.sim2.modules.camera.module import SimCamera, SimCameraConfig
from dimos.packages.sim2.protocols.drives import usd_drives
from dimos.packages.sim2.protocols.sim import (
    JointCommand,
    SimSensor,
    SimSensorConfig,
    SimulatedRobot,
    world_action,
)
from dimos.packages.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.go2.body_sim import GO2_BODY as BODY
from dimos.robot.unitree.go2.connection import _camera_info_static
from dimos.robot.unitree.go2.constants import CMD_VEL_TIMEOUT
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


class Go2WebRtcSim(SimSensor):
    """A Go2 the world moves: cmd_vel sets the velocity its body slides and turns at (until it times out), and walls stop it."""

    config: Go2WebRtcSimConfig
    # Its L1's frame and its front camera's, where an L1 (SimL1) and the camera (Go2FrontCameraSim) mount as on the real one.
    mounts = Mounts(f"{BODY}/l1", f"{BODY}/camera_link")
    cmd_vel: In[Twist]
    world_actions: Out[WorldAction]
    odom: Out[Odometry]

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

    async def main(self) -> AsyncIterator[None]:
        self._world = self.mirror_world()
        driving = asyncio.create_task(self._drive())
        yield
        driving.cancel()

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


# The front camera's optical frame on its mount (x forward), z forward, x right and y down, as the real Go2's camera_optical sits on its camera_link.
_FRONT_CAMERA_USD = """#usda 1.0
(defaultPrim = "go2_front_camera")
def Xform "go2_front_camera" {
    def Xform "camera_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "camera_optical" (prepend apiSchemas = ["IsaacSiteAPI"]) {
            custom string isaac:description = "optical frame"
            custom uniform token isaac:forwardAxis = "Z"
            quatf xformOp:orient = (0.5, -0.5, 0.5, -0.5)
            uniform token[] xformOpOrder = ["xformOp:orient"]
        }
    }
}
"""


class Go2FrontCameraSimConfig(SimCameraConfig):
    # No body of its own: the Go2's head holds it.
    usd: UsdModel = Field(default_factory=lambda: UsdModel.from_layer(_FRONT_CAMERA_USD))
    tf_frames_local: dict[str, str] = {
        "camera_optical": "go2_front_camera/camera_link/camera_optical"
    }
    # The real one's lens (front_camera_720.yaml) at this scale of its 1280x720, drawn as a centered pinhole of its vertical field of view.
    scale: float = 0.5
    rate_hz: float = 30.0

    @model_validator(mode="before")
    @classmethod
    def _camera_body(cls, data: Any) -> Any:
        return data

    @model_validator(mode="after")
    def _real_lens(self) -> "Go2FrontCameraSimConfig":
        real = _camera_info_static()
        self.width, self.height = round(real.width * self.scale), round(real.height * self.scale)
        self.fovy = math.degrees(2 * math.atan(real.height / 2 / real.K[4]))
        return self


class Go2FrontCameraSim(SimCamera):
    """The Go2's front camera, on its camera_link mount: color images and their camera_info, as a real Go2's GO2Connection sends them."""

    config: Go2FrontCameraSimConfig
