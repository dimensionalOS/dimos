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

"""
MovementManager: click-to-goal relay + teleop/nav velocity mux.

NOTE: this should be majorly updated/reworked when mustafa's trajectory controller lands
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.std_msgs.Bool import Bool
from dimos.navigation.spec import NO_HEADING, cancel_goal
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# without this you can (basically) click into infinity in rerun (not good for the planner)
MAX_CLICK_HORIZONTAL_M = 500.0
MAX_CLICK_VERTICAL_M = 50.0


class MovementManagerConfig(ModuleConfig):
    tele_cooldown_sec: float = 1.0
    tele_cmd_vel_scaling: Twist = Twist(Vector3(1, 1, 1), Vector3(1, 1, 1))


class MovementManager(Module):
    """Combine tele_cmd_vel (keyboard controls) and nav_cmd_vel in a sane way, output cmd_vel"""

    config: MovementManagerConfig

    clicked_point: In[PointStamped]
    nav_cmd_vel: In[Twist]
    tele_cmd_vel: In[Twist]

    goal: Out[PoseStamped]
    way_point: Out[PointStamped]
    cmd_vel: Out[Twist]
    stop_movement: Out[Bool]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.RLock()
        self._teleop_active = False
        self._last_teleop_time = 0.0
        self._source = "idle"

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.clicked_point.subscribe(self._on_click)))
        self.register_disposable(Disposable(self.nav_cmd_vel.subscribe(self._on_nav)))
        self.register_disposable(Disposable(self.tele_cmd_vel.subscribe(self._on_teleop)))

    @rpc
    def stop(self) -> None:
        with self._lock:
            self._teleop_active = False
        super().stop()

    @rpc
    def stop_motion(self) -> None:
        """Cancel navigation and send zero velocity, keeping the balancing policy active."""
        self._on_teleop(Twist())

    @rpc
    def movement_status(self) -> dict[str, str | float]:
        """Report the last selected command source and remaining teleop priority time."""
        with self._lock:
            remaining = (
                max(
                    0.0, self.config.tele_cooldown_sec - (time.monotonic() - self._last_teleop_time)
                )
                if self._teleop_active
                else 0.0
            )
            return {"source": self._source, "teleop_override_remaining_seconds": remaining}

    def _on_click(self, msg: PointStamped) -> None:
        if not all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            logger.warning("Ignored invalid click", x=msg.x, y=msg.y, z=msg.z)
            return
        if (
            abs(msg.x) > MAX_CLICK_HORIZONTAL_M
            or abs(msg.y) > MAX_CLICK_HORIZONTAL_M
            or abs(msg.z) > MAX_CLICK_VERTICAL_M
        ):
            logger.warning("Ignored out-of-range click", x=msg.x, y=msg.y, z=msg.z)
            return

        logger.debug("Goal", x=round(msg.x, 1), y=round(msg.y, 1), z=round(msg.z, 1))
        self.way_point.publish(msg)
        self.goal.publish(
            PoseStamped(
                ts=msg.ts,
                frame_id=msg.frame_id,
                position=[msg.x, msg.y, msg.z],
                orientation=NO_HEADING,
            )
        )

    def _cancel_goal(self) -> None:
        self.stop_movement.publish(Bool(data=True))
        # NOTE: this NaN goal is more of a safety fallback.
        # It can be REALLY bad if a robot is supposed to stop moving but wont
        # we should probably think a more robust/strict requirement on planners
        cancel = PointStamped(
            ts=time.time(), frame_id="map", x=float("nan"), y=float("nan"), z=float("nan")
        )
        self.way_point.publish(cancel)
        self.goal.publish(cancel_goal(frame_id="map"))

    def _on_nav(self, msg: Twist) -> None:
        with self._lock:
            if self._teleop_active:
                # check if cooldown has expired
                elapsed = time.monotonic() - self._last_teleop_time
                if elapsed < self.config.tele_cooldown_sec:
                    return
                self._teleop_active = False
            self._source = "navigation"
            self.cmd_vel.publish(msg)

    def _on_teleop(self, msg: Twist) -> None:
        with self._lock:
            if (
                not self._teleop_active
                or time.monotonic() - self._last_teleop_time >= self.config.tele_cooldown_sec
            ):
                logger.info(
                    "MovementManager: cancelling navigation via stop_movement",
                    reason="Received tele_cmd_vel",
                )
            self._teleop_active = True
            self._last_teleop_time = time.monotonic()
            self._source = "teleoperation"

            # Serialize cancellation and publication with nav and operator stop.
            self._cancel_goal()

            scale = self.config.tele_cmd_vel_scaling
            scaled = Twist(
                linear=Vector3(
                    msg.linear.x * scale.linear.x,
                    msg.linear.y * scale.linear.y,
                    msg.linear.z * scale.linear.z,
                ),
                angular=Vector3(
                    msg.angular.x * scale.angular.x,
                    msg.angular.y * scale.angular.y,
                    msg.angular.z * scale.angular.z,
                ),
            )
            self.cmd_vel.publish(scaled)
