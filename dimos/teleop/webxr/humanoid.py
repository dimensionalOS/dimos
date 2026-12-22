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

"""Humanoid controls from any WebXR headset, with optional body tracking."""

import json
import math
import time
from typing import Any, Literal

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from reactivex.disposable import Disposable
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.teleop.webxr.body_tracking import BodyTrackingMode
from dimos.teleop.webxr.controller_types import Buttons, Hand, WebXRControllerState
from dimos.teleop.webxr.extensions import VideoArmTeleopConfig, VideoArmTeleopModule, _push_jpeg


class HumanoidWebXRConfig(VideoArmTeleopConfig):
    policy: Literal[
        "sonic",
        "humanoid_gpt",
        "holosoma_local",
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ] = "sonic"
    body_tracking_mode: BodyTrackingMode = "optional"
    input_timeout_s: float = 1.0
    policy_switching: Literal["off", "stationary_hgpt"] = "off"
    direct_trigger_gripper: bool = True


class HumanoidWebXRTeleopModule(VideoArmTeleopModule):
    """Send body references, controller buttons, gripper commands and locomotion."""

    config: HumanoidWebXRConfig
    tele_cmd_vel: Out[Twist]
    webxr_head: In[PoseStamped]
    head_pose: Out[PoseStamped]
    left_wrist_image: In[Image]
    right_wrist_image: In[Image]
    teleop_status: In[String]
    teleop_control_command: Out[String]

    @rpc
    def get_teleop_help(self) -> str:
        """Return the controller instructions for this input backend."""
        if self.config.policy_switching == "stationary_hgpt":
            return (
                "Simulation switching: read the active policy and transfer result in "
                "ControlCoordinator.policy_handover_status. Only stationary unloaded SONIC to HGPT "
                "is available; leave pose tracking and release drive before requesting it. "
                "L3 enters/leaves three-point tracking. Left stick moves; right stick turns. "
                "After switching to HGPT, driving leaves pose tracking; R3 selects walking and "
                "L3 returns to three-point tracking. Walking with tracked hands is not qualified. "
                "Grip + trigger controls grippers; A records; all four face buttons latch STOP."
            )
        if self.config.policy.startswith("holosoma_global_"):
            return (
                "Global simulation: L3 enters/leaves three-point tracking; look forward to calibrate. "
                "Move hands continuously, without holding grips. Left stick moves and right stick turns "
                "while preserving hand tracking. Desktop driving follows the same path. "
                "R3 selects walking with the last wrist targets. The torso is prescribed from robot FK, "
                "not measured from the headset. Tracking loss freezes targets; L3 recalibrates and resumes. "
                "Grip + trigger operates each gripper; A records; all four face buttons latch STOP. "
                "Ankle/body input is not qualified yet."
            )
        if self.config.policy == "holosoma_local":
            return (
                "Holosoma is currently available for dense-reference simulation qualification. "
                "Controller/body tracking and live driving are not available yet. "
                "Grip + trigger operates each gripper; A records; all four face buttons latch STOP."
            )
        if self.config.policy == "humanoid_gpt":
            return (
                "L3: enter/leave continuous three-point tracking. R3: enter/leave walk mode. "
                "Left stick moves and right stick turns, selecting walk mode on movement. "
                "Desktop drive controls work the same way. Walking leaves pose tracking; "
                "use L3 to return to three-point tracking. "
                "Tracking loss holds the last reference; use L3 to recalibrate. "
                "Grip + trigger operates each gripper; A records; all four face buttons latch STOP. "
                "A+X enters/leaves full-body tracking when hips, wrists, ankles and torso are available."
            )
        return (
            "Left stick click: enter/leave three-point tracking (head and both controllers). "
            "Look forward with hands in a comfortable neutral pose when entering; "
            "then move continuously, without holding grips. "
            "A+X: enter/leave full-body tracking with calibrated ankle trackers. "
            "To switch back to three-point, leave full-body with A+X, wait one second, "
            "then click the left stick. Left stick moves; right stick turns. "
            "Grip + trigger controls each gripper. All four face buttons latch STOP."
        )

    @rpc
    def build(self) -> None:
        super().build()
        for stream, cb in (
            (self.left_wrist_image, self._on_left_wrist_image),
            (self.right_wrist_image, self._on_right_wrist_image),
            (self.teleop_status, self._on_teleop_status),
        ):
            if stream.connection is not None or stream._transport is not None:
                self.register_disposable(Disposable(stream.subscribe(cb)))

    async def handle_webxr_head(self, pose: PoseStamped) -> None:
        """Forward the raw WebXR viewer pose to the same reference owner."""
        self.head_pose.publish(pose)

    def _on_left_wrist_image(self, msg: Image) -> None:
        _push_jpeg(self, msg, self.config.wrist_jpeg_quality, channel=1)

    def _on_right_wrist_image(self, msg: Image) -> None:
        _push_jpeg(self, msg, self.config.wrist_jpeg_quality, channel=2)

    def _on_teleop_status(self, msg: String) -> None:
        with self._lock:
            self._latest_teleop_status_json = msg.data
        self._broadcast_text(msg.data)

    def _on_control_action(self, action: str) -> None:
        self.teleop_control_command.publish(
            String(data=json.dumps({"action": action}, separators=(",", ":")))
        )

    def _on_pose(self, msg: PoseStamped) -> None:
        """The policy task calibrates raw WebXR poses together with the headset heading."""
        if msg.frame_id == "head":
            self.head_pose.publish(msg)
            return
        hand = self._resolve_hand(msg.frame_id)
        with self._lock:
            self._current_poses[hand] = msg
            self._last_pose_update[hand] = time.monotonic()
        # Preserve each XR capture instead of resampling each hand's cache at
        # 50 Hz. The reference owner joins these with the same frame's head.
        self._publish_msg(hand, msg)

    def _should_publish(self, hand: Hand) -> bool:
        """Poses are forwarded on receipt; the timer only publishes controls."""
        return False

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._was_moving = False
        self._last_gripper_opening: dict[Hand, float | None] = {
            Hand.LEFT: None,
            Hand.RIGHT: None,
        }

    def _publish_gripper_commands(
        self,
        left: WebXRControllerState | None,
        right: WebXRControllerState | None,
        buttons: Buttons,
    ) -> None:
        """Drive Dex1 grippers directly from analog triggers (with deadband) or grip+trigger."""
        if not self.config.direct_trigger_gripper:
            super()._publish_gripper_commands(left, right, buttons)
            return
        controllers = {Hand.LEFT: left, Hand.RIGHT: right}
        outputs = {
            Hand.LEFT: self.left_gripper_command,
            Hand.RIGHT: self.right_gripper_command,
        }
        for hand, controller in controllers.items():
            if controller is None:
                continue
            trig = float(controller.trigger)
            if not math.isfinite(trig):
                continue
            trig = 0.0 if trig < 0.02 else 1.0 if trig > 0.98 else round(trig, 2)
            opening = round(1.0 - trig, 2)
            prev = self._last_gripper_opening[hand]
            if prev is None and trig == 0.0 and not self._gripper_is_enabled(hand, buttons):
                continue
            if prev != opening or self._gripper_is_enabled(hand, buttons):
                self._last_gripper_opening[hand] = opening
                outputs[hand].publish(Float32(data=opening))

    def _on_joy(self, msg: Joy) -> bool:
        """Forward stick transitions even when a whole click fits between control ticks."""
        with self._lock:
            hand = self._resolve_hand(msg.frame_id)
            previous = self._controllers[hand]
            if not super()._on_joy(msg):
                return False
            current = self._controllers[hand]
            was_pressed = previous is not None and previous.thumbstick_press
            if current is None or current.thumbstick_press == was_pressed:
                return True

            # Use the same lease and button packing as the periodic heartbeat.
            self._expire_stale_state(time.monotonic())
            left, right = self._controllers[Hand.LEFT], self._controllers[Hand.RIGHT]
            if left is not None and right is not None:
                self._publish_button_state(left, right)
            return True

    def _publish_button_state(
        self, left: WebXRControllerState | None, right: WebXRControllerState | None
    ) -> None:
        # Missing controllers must expire the policy's button lease, not look
        # like a continuous stream of freshly released buttons.
        if left is not None and right is not None:
            super()._publish_button_state(left, right)

        def axis(value: float) -> float:
            return max(-1.0, min(1.0, value)) if math.isfinite(value) and abs(value) > 0.15 else 0.0

        vx = -axis(left.thumbstick.y) * 0.5 if left else 0.0
        vy = -axis(left.thumbstick.x) * 0.25 if left else 0.0
        yaw = -axis(right.thumbstick.x) * 0.6 if right else 0.0
        switching = bool(
            left and right and ((left.primary and right.primary) or left.thumbstick_press)
        )
        if switching:
            vx = vy = yaw = 0.0
        moving = bool(vx or vy or yaw)
        if moving or self._was_moving or switching:
            self.tele_cmd_vel.publish(Twist(linear=(vx, vy, 0.0), angular=(0.0, 0.0, yaw)))
        self._was_moving = moving
