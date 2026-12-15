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

"""R1 motion groups shared by every coordinator command source, and the drive boost."""

from collections.abc import Callable
import threading
from typing import Any

from dimos.control.motion_limits import MotionGroup
from dimos.robot.galaxea.r1pro.config import R1PRO_BODY_AXES
from dimos.robot.galaxea.r1pro.joylo import ARMS, JAWS, TORSO


def motion_groups(
    *,
    arm_rate: float = 0.75,
    arm_ceiling: float = 1.0,
    torso_rate: float = 0.3,
    torso_ceiling: float = 0.5,
    base_speed: float = 0.3,
    yaw_speed: float = 0.6,
) -> dict[str, MotionGroup]:
    return {
        "arm_rate": MotionGroup(
            joints=ARMS, rate=arm_rate, ceiling=arm_ceiling, label="Arm tracking"
        ),
        "torso_rate": MotionGroup(
            joints=TORSO,
            rate=torso_rate,
            ceiling=torso_ceiling,
            label="Torso tracking",
            coordinated=True,
        ),
        "base_speed": MotionGroup(
            joints=R1PRO_BODY_AXES[:2],
            rate=base_speed,
            ceiling=0.5,
            unit="m/s",
            label="Drive speed",
        ),
        "yaw_speed": MotionGroup(
            joints=R1PRO_BODY_AXES[2:], rate=yaw_speed, ceiling=2.0, label="Turn speed"
        ),
        "gripper_rate": MotionGroup(
            joints=JAWS, rate=0.3, ceiling=0.3, unit="m/s", label="Gripper opening"
        ),
    }


class SpeedBoost:
    """Raise the shared Drive speed and Turn speed while boost is on; put the earlier ones back after.

    The coordinator caps the chassis at these shared settings, so a faster stick
    alone does nothing. speeds returns the settings as the coordinator's
    get_motion_limits does; change sets some rates, such as {"base_speed": 0.5}.
    boost gives the raised rates (m/s, rad/s); a setting already at or above its
    boost rate is left alone. A change waits for the coordinator, so each runs on
    its own thread, called name.
    """

    def __init__(
        self,
        name: str,
        boost: dict[str, float],
        speeds: Callable[[], dict[str, dict[str, Any]]],
        change: Callable[[dict[str, float]], object],
    ) -> None:
        self._name, self._boost, self._speeds, self._change = name, boost, speeds, change
        self._on = False
        # The settings boost raised, at what they were before (None while nothing is raised).
        self._unboosted: dict[str, float] | None = None
        self._lock = threading.Lock()

    def set(self, on: bool) -> None:
        """Ask for boost on or off; called every tick, it acts only on a change."""
        if on != self._on:
            self._on = on
            threading.Thread(target=self._sync, name=self._name, daemon=True).start()

    def stop(self) -> None:
        """End boost and put the earlier speeds back, waiting at most 1 s for the coordinator."""
        self._on = False
        restore = threading.Thread(target=self._sync, name=self._name, daemon=True)
        restore.start()
        restore.join(timeout=1.0)

    def _sync(self) -> None:
        with self._lock:
            if self._on and self._unboosted is None:
                settings = self._speeds()
                raised = {
                    name: settings[name]["rate"]
                    for name, rate in self._boost.items()
                    if settings[name]["rate"] < rate
                }
                self._change({name: self._boost[name] for name in raised})
                self._unboosted = raised
            elif not self._on and self._unboosted is not None:
                self._change(self._unboosted)
                self._unboosted = None
