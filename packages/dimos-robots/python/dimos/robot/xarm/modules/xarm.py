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

"""UFACTORY's xArm 6 and xArm 7, each with the xArm Gripper, as hardware modules driven by a Rust process over the arm's own TCP protocol. Joint targets (rad) come in on ``position_command`` and joint speeds (rad/s) on ``velocity_command``; the gripper is the USD joint its fingers follow (0 rad open, closed at its upper limit). ``joint_state`` goes out with each real-time report the arm pushes, the gripper in a message of its own. Joints are named by their USD names under the namespace, e.g. ``arm/joint1`` under ``arm``. Once the arm reports an error, or is stopped from outside dimos (xArm Studio, its stop button), it takes no command until a true arrives on ``clear_errors``."""

from __future__ import annotations

from functools import cache
import math
from pathlib import Path
from typing import Any

from pydantic import model_validator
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
from dimos.robot.assets.model import JointDescription, UsdModel
from dimos.utils.usd_utils.pxr import load_pxr

_ASSETS = Path(__file__).parents[1] / "assets"
# PhysX's joint speed limit attribute, in degrees per second.
_MAX_VELOCITY = "physxJoint:maxJointVelocity"


class XArmConfig(NativeModuleConfig, HardwareModuleConfig):
    stdin_config: bool = True
    # The arm's controller.
    ip: str
    # How long to wait for the controller to accept the connection; raise it on a slow link.
    connect_timeout_s: float = 5.0
    # How long to wait for the controller to answer a request, or for its next pushed report before the arm counts as lost: UFACTORY's SDK waits 2 s.
    reply_timeout_s: float = 2.0
    # Turning the motors on answers slower: the SDK waits 5 s for it.
    enable_timeout_s: float = 5.0
    # The gripper is read once per this many real-time reports the arm pushes; each read costs one request on the arm's link.
    gripper_read_every: int = 10
    # Joint targets are refused once the arm's newest real-time report (or joint edge on tf) is older than this; raise it on a lossy link.
    stale_after_s: float = 0.1
    # The gripper joint's angle when closed (rad); None reads it from the USD's joint limit.
    gripper_closed_rad: float | None = None
    # How far a joint target may be from where the joint is, in seconds at max_joint_speed; raise it for a planner that sends sparser targets.
    jump_limit_s: float = 0.1
    # The arm joints' top speed (rad/s); None reads the slowest arm joint's limit from the USD. Lower it to tighten the jump check.
    max_joint_speed: float | None = None
    # Steer by the joint angles on tf (another module's estimate) instead of the encoders; off when this arm publishes its own (publish_dynamic_tf).
    joints_from_tf: bool = False
    # With joints_from_tf: each arm joint's tf edge and placement from the USD, which start() fills in once the namespace is known.
    tf_joints: list[dict[str, Any]] = []
    # The arm joints' names on the graph, base to tip, and the gripper joint's: start() fills them in from the USD once the namespace is known.
    arm_joints: list[str] = []
    gripper_joint: str = ""
    # How long the arm keeps a joint speed without a newer one before it stops by itself; raise it if speeds arrive late on a laggy link, lower it to stop sooner.
    velocity_hold_s: float = 0.2

    @model_validator(mode="after")
    def _limits_from_models(self) -> Self:
        arm, gripper = arm_and_gripper_joints(self.usd)
        if self.gripper_closed_rad is None:
            if gripper.upper is None:
                raise ValueError(
                    f"the xArm USD's gripper joint {gripper.name} has no upper limit to close to"
                )
            self.gripper_closed_rad = gripper.upper
        if self.max_joint_speed is None:
            self.max_joint_speed = _slowest_joint_speed(self.usd.usd, tuple(j.name for j in arm))
        return self


def arm_and_gripper_joints(usd: UsdModel) -> tuple[list[JointDescription], JointDescription]:
    """The arm's joints base to tip, and the gripper's: the one moving joint the gripper's other joints follow."""
    moving = [j for j in usd.joints if j.type not in ("fixed", "floating", "planar")]
    leaders = {j.mimic[0] for j in moving if j.mimic is not None}
    if len(leaders) != 1:
        raise ValueError(f"the xArm USD's gripper joints follow {sorted(leaders)}, not one joint")
    (gripper,) = (j for j in moving if j.name in leaders)
    by_child = {j.child_link: j for j in usd.joints}

    def depth(joint: JointDescription) -> int:
        above = by_child.get(joint.parent_link)
        return 0 if above is None else 1 + depth(above)

    arm = sorted((j for j in moving if j.mimic is None and j is not gripper), key=depth)
    return arm, gripper


@cache
def _slowest_joint_speed(usd: str, names: tuple[str, ...]) -> float:
    """The slowest of the joints ``names``' speed limits (rad/s): the USD's physxJoint:maxJointVelocity on each."""
    # Read off the layer itself, so the meshes it references are never opened.
    layer = load_pxr().Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(usd)
    limits = [
        math.radians(joint.attributes[_MAX_VELOCITY].default)
        for top in layer.rootPrims
        for joint in top.nameChildren
        if joint.name in names and _MAX_VELOCITY in joint.attributes
    ]
    if not limits:
        raise ValueError(f"the xArm USD gives no arm joint a {_MAX_VELOCITY}")
    return min(limits)


class XArm6Config(XArmConfig, NativeModuleConfig):
    source_dir: str | None = "packages/dimos-robots/crates/xarm6-driver"
    build_command: str | None = "nix build -L -f ../../../../native/rust xarm6-driver"
    executable: str = "result/bin/xarm6_native"
    usd: UsdModel = UsdModel.from_file(_ASSETS / "xarm6.usda")


class XArm7Config(XArmConfig, NativeModuleConfig):
    source_dir: str | None = "packages/dimos-robots/crates/xarm7-driver"
    build_command: str | None = "nix build -L -f ../../../../native/rust xarm7-driver"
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
        # Its joint names and frame ids follow its namespace, known only once deployed.
        arm, gripper = arm_and_gripper_joints(self.config.usd)
        prefix = f"{self.namespace}/" if self.namespace else ""
        self.config.arm_joints = [prefix + j.name for j in arm]
        self.config.gripper_joint = prefix + gripper.name
        if self.config.joints_from_tf:
            self.config.tf_joints = _tf_joints(
                self.config.usd,
                hardware_frame_ids(self.config.usd, self.config.tf_frames_local, self.namespace),
            )
        super().start()


def _tf_joints(usd: UsdModel, frame_ids: dict[str, str]) -> list[dict[str, Any]]:
    """Each arm joint base to tip: its tf edge and its placement, to read its angle back from tf."""
    arm, _ = arm_and_gripper_joints(usd)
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
