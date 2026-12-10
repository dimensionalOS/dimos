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

"""UFACTORY's xArm 6 and xArm 7, each with the xArm Gripper, as hardware modules driven by a Rust process over the arm's own TCP protocol. Joint targets (rad) come in on ``position_command`` and joint speeds (rad/s) on ``velocity_command``; the gripper is its USD joint ``drive_joint`` (0 rad open, 0.85 rad closed). ``joint_state`` goes out at ``read_hz``, the gripper in a message of its own. Joints are named beside ``link_base``'s frame id, e.g. ``arm/joint1`` under the namespace ``arm``. Once the arm reports an error, or is stopped from outside dimos (xArm Studio, its stop button), it takes no command until a true arrives on ``clear_errors``."""

from __future__ import annotations

from functools import cache
import math
from pathlib import Path
import re
from typing import Any

from pydantic import Field, model_validator
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import (
    HardwareModuleConfig,
    hardware_frame_ids,
    native_hardware_module,
)
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import load_pxr

_ASSETS = Path(__file__).parent / "assets"
# PhysX's joint speed limit attribute, in degrees per second.
_MAX_VELOCITY = "physxJoint:maxJointVelocity"


class XArmConfig(NativeModuleConfig, HardwareModuleConfig):
    stdin_config: bool = True
    # The frame the joint names sit beside: joint1 is named beside link_base's frame id.
    tf_frames_local: dict[str, str] = Field(default_factory=lambda: {"link_base": "xarm/link_base"})
    # The arm's controller.
    ip: str
    # How long to wait for the controller to accept the connection; raise it on a slow link.
    connect_timeout_s: float = 5.0
    # How long to wait for the controller to answer a request: UFACTORY's SDK waits 2 s.
    reply_timeout_s: float = 2.0
    # Turning the motors on answers slower: the SDK waits 5 s for it.
    enable_timeout_s: float = 5.0
    # How often the joints are read and joint_state goes out; lower it to load a slow link less.
    read_hz: float = 100.0
    # How often the gripper is read; each read costs one request on the arm's link.
    gripper_read_hz: float = 10.0
    # Joint targets are refused once this many readings in a row are missed.
    stale_after_readings: int = 10
    # The gripper's drive_joint angle when closed (rad); None reads it from the USD's joint limit.
    gripper_closed_rad: float | None = None
    # How far a joint target may be from where the joint is, in seconds at max_joint_speed.
    jump_limit_s: float = 0.1
    # The arm joints' top speed (rad/s); None reads the slowest arm joint's limit from the USD. Lower it to tighten the jump check.
    max_joint_speed: float | None = None
    # Steer by the joint angles on tf (another module's estimate) instead of the encoders; off when this arm publishes its own (publish_dynamic_tf).
    joints_from_tf: bool = False
    # With joints_from_tf: each arm joint's tf edge and placement from the USD, which start() fills in once the namespace is known.
    tf_joints: list[dict[str, Any]] = []
    # How long the arm keeps a joint speed without a newer one before it stops by itself.
    velocity_hold_s: float = 0.2

    @model_validator(mode="after")
    def _limits_from_models(self) -> Self:
        if self.gripper_closed_rad is None:
            drive = next((j for j in self.usd.joints if j.name == "drive_joint"), None)
            if drive is None or drive.upper is None:
                raise ValueError(
                    "the xArm USD has no drive_joint with an upper limit to close the gripper to"
                )
            self.gripper_closed_rad = drive.upper
        if self.max_joint_speed is None:
            self.max_joint_speed = _slowest_arm_joint_speed(self.usd.usd)
        return self


@cache
def _slowest_arm_joint_speed(usd: str) -> float:
    """The slowest arm joint's speed limit (rad/s): the USD's physxJoint:maxJointVelocity on joint1, joint2, ..."""
    # Read off the layer itself, so the meshes it references are never opened.
    layer = load_pxr().Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(usd)
    limits = [
        math.radians(joint.attributes[_MAX_VELOCITY].default)
        for top in layer.rootPrims
        for joint in top.nameChildren
        if joint.name.startswith("joint") and _MAX_VELOCITY in joint.attributes
    ]
    if not limits:
        raise ValueError(f"the xArm USD gives no arm joint a {_MAX_VELOCITY}")
    return min(limits)


class XArm6Config(XArmConfig, NativeModuleConfig):
    source_dir: str | None = "packages/xarm/modules/xarm6_driver"
    build_command: str | None = "nix build -L path:."
    executable: str = "result/bin/xarm6_native"
    usd: UsdModel = UsdModel.from_file(_ASSETS / "xarm6.usda")


class XArm7Config(XArmConfig, NativeModuleConfig):
    source_dir: str | None = "packages/xarm/modules/xarm7_driver"
    build_command: str | None = "nix build -L path:."
    executable: str = "result/bin/xarm7_native"
    usd: UsdModel = UsdModel.from_file(_ASSETS / "xarm7.usda")


class _XArm(NativeModule):
    config: XArmConfig

    position_command: In[JointState]
    velocity_command: In[JointState]
    clear_errors: In[Bool]
    joint_state: Out[JointState]

    @rpc
    def start(self) -> None:
        # Its frame ids follow its namespace, known only once deployed.
        if self.config.joints_from_tf:
            self.config.tf_joints = _tf_joints(
                self.config.usd,
                hardware_frame_ids(self.config.usd, self.config.tf_frames_local, self.namespace),
            )
        super().start()


def _tf_joints(usd: UsdModel, frame_ids: dict[str, str]) -> list[dict[str, Any]]:
    """Each arm joint (joint1, joint2, ...) in order: its tf edge and its placement, to read its angle back from tf."""
    numbered = [(m, j) for j in usd.joints if (m := re.fullmatch(r"joint(\d+)", j.name))]
    arm = [j for _, j in sorted(numbered, key=lambda pair: int(pair[0][1]))]
    return [
        {
            "parent": frame_ids[j.parent_link],
            "child": frame_ids[j.child_link],
            "xyz": list(j.origin_xyz),
            "quat": Rotation.from_euler("xyz", j.origin_rpy).as_quat().tolist(),
            "axis": list(j.axis),
        }
        for j in arm
    ]


@native_hardware_module
class XArm6(_XArm):
    config: XArm6Config


@native_hardware_module
class XArm7(_XArm):
    config: XArm7Config
