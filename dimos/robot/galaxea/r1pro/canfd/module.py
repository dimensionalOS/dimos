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

"""The R1 Pro CAN FD bus by the native ``r1pro_canfd`` module: every feedback frame published, and the vendor's
command path (HDAS plus the mobiman nodes between dimos and HDAS) reproduced in Rust.

Reads every frame on ``can0`` (a raw SocketCAN FD socket, no filter) and publishes each as it arrives, stamped
with the kernel's receive time:

- ``chassis_imu`` / ``torso_imu``: orientation from the vendor's roll/pitch/yaw, gyro in rad/s (the vendor's
  deg/s unit is inferred), acceleration in m/s^2.
- ``battery``: voltage, current (sign unproven) and percentage; charging status is always UNKNOWN.
- ``joint_state``: one message per CAN frame, so each carries one group: torso (4), left arm (7), right arm (7),
  or one gripper (jaw opening in m). Names are ``joints.py``'s, prefixed ``r1pro/`` like the connection's.
- ``wheel_state``: steer angles (rad) and rates, then wheel speeds in the vendor's m/s (UNVERIFIED, wheel
  positions NaN).
- ``wheel_odometry``: planar pose integrated from 0x030 wheel feedback (no vendor equivalent), ``odom_frame_id`` ->
  ``frame_id``; the matching tf edge only with ``publish_odom_tf`` (off: Point-LIO owns base_link's parent).
- ``estop``: true on every 0x001 frame; 0x033 chassis errors give their EMERGENCY_STOP bit. No release frame
  is known, so nothing publishes false except a 0x033 frame.
- ``diagnostics``: motor error words, arm temperatures and board versions.

Commands take what ``R1ProConnection`` sends the vendor today and run them through r1-canfd's ports of the vendor
loops, each at its own rate (r1-canfd ``LOGIC_VS_VENDOR.md``):

- ``cmd_vel``: chassis_control_node's 20 ms loop (``chassis_authority``: ``gatekeeper`` as deployed, or the
  vendor's ``remote_mode``) -> 0x031.
- ``left_arm_command`` / ``right_arm_command`` (position = 7 targets) and ``torso_command`` (4): the joint
  tracker's planner, gains and gravity feed-forward (from ``gravity_urdf``) -> 0x050 / 0x060 / 0x041.
- ``left_gripper_command`` / ``right_gripper_command`` (jaw opening in m): r1_gripper_controller's 2 ms loop ->
  0x051 / 0x061. HDAS's fan level goes out every 0.5 s on 0x023.

``transmit`` off (shadow): everything is computed but only written to ``frame_log`` (candump -L, interface
``shadow``) for diffing against the vendor's real frames. On: also sent, from a second, send-only socket.

Adding it to an R1 Pro blueprint next to ``R1ProConnection``, whose ``joint_state`` it would otherwise share::

    from dimos.robot.galaxea.r1pro.canfd.module import R1ProCanFd

    autoconnect(
        ...,
        R1ProCanFd.blueprint().remappings(
            [(R1ProCanFd, "joint_state", "canfd_joint_state")]
        ),
    )

Building before ``r1-canfd`` is published (cargo, from ``rust/``), against a local checkout of it::

    git config url."file://$HOME/repos/r1-canfd-rust".insteadOf https://github.com/jeff-hykin/r1-canfd-rust
    CARGO_NET_GIT_FETCH_WITH_CLI=true cargo build --release

or, per command, ``GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=url.file://$HOME/repos/r1-canfd-rust.insteadOf
GIT_CONFIG_VALUE_0=https://github.com/jeff-hykin/r1-canfd-rust`` in place of the ``git config``. Either way the
local checkout must hold the pinned rev, and ``Cargo.lock`` stays as committed. ``nix build`` needs the
pinned rev published on GitHub.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from dimos_lcm.diagnostic_msgs import DiagnosticArray
from pydantic import Field

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.galaxea.r1pro.joints import (
    GRIPPER_JOINTS,
    LEFT_ARM_JOINTS,
    NAMESPACE,
    RIGHT_ARM_JOINTS,
    STEER_JOINTS,
    TORSO_JOINTS,
    WHEEL_JOINTS,
)


class R1ProCanFdConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/robot/galaxea/r1pro/canfd/rust"
    executable: str = "result/bin/r1pro_canfd"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True
    base_fields: frozenset[str] = frozenset({"frame_id"})

    # SocketCAN interface, already up in FD mode by the vendor boot script.
    interface: str = "can0"
    # Stamped on joint_state, wheel_state, battery and diagnostics.
    frame_id: str = "base_link"
    # The IMU links of the vendor URDF (r1pro_2026.urdf).
    chassis_imu_frame_id: str = "imu_chassis_link"
    torso_imu_frame_id: str = "imu_torso_link"
    joint_name_prefix: str = f"{NAMESPACE}/"
    # Joint names in CAN order (steer and wheel: front-left, front-right, rear).
    torso_joints: list[str] = list(TORSO_JOINTS)
    left_arm_joints: list[str] = list(LEFT_ARM_JOINTS)
    right_arm_joints: list[str] = list(RIGHT_ARM_JOINTS)
    gripper_joints: list[str] = list(GRIPPER_JOINTS)
    steer_joints: list[str] = list(STEER_JOINTS)
    wheel_joints: list[str] = list(WHEEL_JOINTS)
    # Full-pack capacity in the BMS's units: HDAS's battery_capacity parameter on this robot.
    battery_full_capacity: float = Field(default=3500.0, gt=0)
    # Off (shadow): commands computed at the vendor's rates and only logged to frame_log. On: also sent on the bus.
    transmit: bool = False
    # candump -L log of every frame sent or (shadow) that would be sent; empty: none.
    frame_log: str = ""
    # "gatekeeper": software always drives (vendor chassis_gatekeeper.py); "remote_mode": RC mode 5 hands over.
    chassis_authority: str = "gatekeeper"
    # Vendor gripper startup sweep; off when joining a running vendor stack (shadow), which already ran it.
    gripper_startup: bool = True
    # Galaxea's URDF for the arms' gravity feed-forward (differs from dimos's); empty means none, and the arms sag.
    gravity_urdf: str = (
        "/home/nvidia/galaxea-dimos/install/mobiman/share/mobiman/urdf/R1_PRO/urdf/r1_pro.urdf"
    )
    odom_frame_id: str = "odom"
    # Point-LIO owns base_link's parent in r1pro-rust, so wheel odometry stays off tf unless asked.
    publish_odom_tf: bool = False


class R1ProCanFd(NativeModule):
    """The R1 Pro's CAN FD bus: feedback out, and the vendor's command path in Rust (sent only with ``transmit``)."""

    config: R1ProCanFdConfig

    chassis_imu: Out[Imu]
    torso_imu: Out[Imu]
    battery: Out[BatteryState]
    joint_state: Out[JointState]
    wheel_state: Out[JointState]
    estop: Out[Bool]
    diagnostics: Out[DiagnosticArray]
    wheel_odometry: Out[Odometry]
    tf: Out[TFMessage]

    # chassis 0x031 (linear.x, linear.y, angular.z), torso 0x041, arms 0x050/0x060, grippers 0x051/0x061.
    cmd_vel: In[Twist]
    torso_command: In[JointState]
    left_arm_command: In[JointState]
    right_arm_command: In[JointState]
    left_gripper_command: In[Float32]
    right_gripper_command: In[Float32]


if TYPE_CHECKING:
    R1ProCanFd()
