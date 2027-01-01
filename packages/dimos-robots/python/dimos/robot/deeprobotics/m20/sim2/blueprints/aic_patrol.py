# Copyright 2026-2027 Dimensional Inc.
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

"""The AIC loop patrol's workflow file and its battery: what the patrol blueprint and the package's smoke test share, without the walking policy (onnxruntime)."""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Any

from pydantic import Field, model_validator

from dimos.robot.deeprobotics.m20.sim2.battery import SimBatteryConfig
from dimos.robot.deeprobotics.m20.sim2.scenes.aic_locations import AIC_LOCATIONS

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

# The patrol workflow the orchestrator runs (the real m20_patrol.toml but for its goals).
PATROL_TOML = Path(__file__).parent / "m20_sim2_patrol.toml"


def patrol_constants() -> dict[str, Any]:
    with PATROL_TOML.open("rb") as file:
        return dict(tomllib.load(file)["constants"])


def patrol_loop_m() -> float:
    """The straight length of one lap of the patrol's stops, back to the first."""
    stops = [AIC_LOCATIONS.locations[name] for name in patrol_constants()["goals"]]
    return sum(
        math.dist((stop.x, stop.y), (next_stop.x, next_stop.y))
        for stop, next_stop in zip(stops, stops[1:] + stops[:1], strict=False)
    )


class AicBatteryConfig(SimBatteryConfig):
    """The battery of the AIC loop patrol, on the scene's charger."""

    # 80% at start, so a patrol runs before it needs the charger.
    initial: float = Field(default=0.8, ge=0.0, le=1.0)
    # Charged on the charger in about 20 s, so a run sees a whole dock, charge and undock.
    charge_per_s: float = Field(default=0.02, ge=0.0)
    charger_xy: tuple[float, float] | None = (
        AIC_LOCATIONS.locations["charger"].x,
        AIC_LOCATIONS.locations["charger"].y,
    )

    @model_validator(mode="before")
    @classmethod
    def drain_over_one_lap(cls, data: Any) -> Any:
        """Left out, drain_per_m is what takes one lap of the patrol's stops (straight between them; the walked path is longer) from initial to the patrol's low mark, so it charges late in its first lap; started at or under the mark, a lap empties it, so it goes to charge at once."""
        if not isinstance(data, dict) or "drain_per_m" in data:
            return data
        initial = data.get("initial", cls.model_fields["initial"].default)
        low = patrol_constants()["low_battery"]
        lap_use = initial - low if initial > low else initial
        return {**data, "drain_per_m": lap_use / patrol_loop_m()}
