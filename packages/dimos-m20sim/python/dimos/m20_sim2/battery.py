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

"""The M20's simulated battery and charger: it drains with the distance walked and charges only while docked on the charger, which docks it only within its radius."""

from __future__ import annotations

from dataclasses import dataclass
import math

from pydantic import BaseModel, Field

from dimos.msgs.raw.sensor_msgs.BatteryState import BatteryState as RawBatteryState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState


class SimBatteryConfig(BaseModel):
    # The charge (0..1) at start.
    initial: float = Field(default=1.0, ge=0.0, le=1.0)
    # Charge used per metre walked, and per second whatever it does.
    drain_per_m: float = Field(default=0.0, ge=0.0)
    drain_per_s: float = Field(default=0.0, ge=0.0)
    # Charge gained per second docked on the charger.
    charge_per_s: float = Field(default=0.0, ge=0.0)
    # The charger's position in the world (x, y, m), None for none; it docks a body within charger_radius_m of it.
    charger_xy: tuple[float, float] | None = None
    charger_radius_m: float = Field(default=1.0, gt=0.0)


@dataclass
class SimBattery:
    """The charge, drained by walking and time, filled while docked; ``update`` takes what changed since the last one, no clock."""

    config: SimBatteryConfig
    percentage: float = math.nan
    docked: bool = False

    def __post_init__(self) -> None:
        if math.isnan(self.percentage):
            self.percentage = self.config.initial

    def update(self, walked_m: float, dt_s: float) -> None:
        if walked_m < 0 or dt_s < 0:
            raise ValueError("distance walked and time passed are never negative")
        c = self.config
        change = (
            c.charge_per_s * dt_s
            if self.docked
            else -(c.drain_per_m * walked_m + c.drain_per_s * dt_s)
        )
        self.percentage = min(1.0, max(0.0, self.percentage + change))

    def at_charger(self, xy: tuple[float, float]) -> bool:
        charger = self.config.charger_xy
        return charger is not None and math.dist(xy, charger) <= self.config.charger_radius_m

    def dock(self, xy: tuple[float, float]) -> None:
        """Dock at ``xy``: it charges from now on; raises RuntimeError away from the charger."""
        charger = self.config.charger_xy
        if charger is None:
            raise RuntimeError("this world has no charger")
        if not self.at_charger(xy):
            raise RuntimeError(
                f"not on the charger: {math.dist(xy, charger):.2f} m from it, which docks within {self.config.charger_radius_m} m"
            )
        self.docked = True

    def undock(self) -> None:
        self.docked = False

    @property
    def power_supply_status(self) -> int:
        """ROS BatteryState's: CHARGING while docked and not full, FULL docked and full, else DISCHARGING."""
        if not self.docked:
            return int(RawBatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        if self.percentage >= 1.0:
            return int(RawBatteryState.POWER_SUPPLY_STATUS_FULL)
        return int(RawBatteryState.POWER_SUPPLY_STATUS_CHARGING)

    def state(self, ts: float, frame_id: str = "") -> BatteryState:
        return BatteryState(
            ts=ts,
            frame_id=frame_id,
            percentage=self.percentage,
            power_supply_status=self.power_supply_status,
        )
