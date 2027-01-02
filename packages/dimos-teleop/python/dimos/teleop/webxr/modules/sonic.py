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

"""SONIC controls from any WebXR headset, with optional body tracking."""

import math
import time
from typing import Any

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.teleop.webxr.body_tracking import BodyTrackingMode
from dimos.teleop.webxr.controller_types import Hand, WebXRControllerState
from dimos.teleop.webxr.extensions import VideoArmTeleopConfig, VideoArmTeleopModule


class SonicWebXRConfig(VideoArmTeleopConfig):
    body_tracking_mode: BodyTrackingMode = "optional"
    input_timeout_s: float = 1.0


class SonicWebXRTeleopModule(VideoArmTeleopModule):
    """Send body references, controller buttons, gripper commands and locomotion."""

    config: SonicWebXRConfig
    tele_cmd_vel: Out[Twist]
    webxr_head: In[PoseStamped]
    head_pose: Out[PoseStamped]

    def _webxr_client_config(self) -> dict[str, Any]:
        return {**super()._webxr_client_config(), "send_head_pose": True}

    @rpc
    def get_teleop_help(self) -> str:
        """Return the controller instructions for this input backend."""
        return (
            "Left stick click: enter/leave three-point tracking (head and both controllers). "
            "Look forward with hands in a comfortable neutral pose when entering; "
            "then move continuously, without holding grips. "
            "A+X: enter/leave full-body tracking with calibrated ankle trackers. "
            "To switch back to three-point, leave full-body with A+X, wait one second, "
            "then click the left stick. Left stick moves; right stick turns. "
            "Grip + trigger controls each gripper. All four face buttons latch STOP."
        )

    async def handle_webxr_head(self, pose: PoseStamped) -> None:
        """Forward the raw WebXR viewer pose to the same reference owner."""
        self.head_pose.publish(pose)

    def _on_pose(self, msg: PoseStamped) -> None:
        """SONIC calibrates raw WebXR poses together with the headset heading."""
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
