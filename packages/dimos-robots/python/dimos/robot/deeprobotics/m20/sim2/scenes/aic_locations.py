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

"""The AIC loop scene's spawn and named locations, read from a TOML file (aic_loop_locations.toml beside this module by default)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.deeprobotics.m20.sim2.scenes.spawn import Spawn

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

AIC_LOCATIONS_FILE = Path(__file__).with_name("aic_loop_locations.toml")


@dataclass(frozen=True)
class Location:
    """A named location in the premap's (the scene's) frame: on the ground, facing ``yaw_deg``."""

    x: float
    y: float
    z: float
    yaw_deg: float

    def pose(self, frame_id: str) -> PoseStamped:
        half = math.radians(self.yaw_deg) / 2
        return PoseStamped(
            ts=0.0,
            frame_id=frame_id,
            position=[self.x, self.y, self.z],
            orientation=[0.0, 0.0, math.sin(half), math.cos(half)],
        )


@dataclass(frozen=True)
class AicLocations:
    """Where the robot spawns, and the named locations (the patrol's stops, the charger) the premap carries."""

    spawn: Spawn
    locations: dict[str, Location]


def _xyz(values: list[float]) -> tuple[float, float, float]:
    x, y, z = (float(v) for v in values)
    return x, y, z


def load_aic_locations(path: Path = AIC_LOCATIONS_FILE) -> AicLocations:
    data = tomllib.loads(Path(path).expanduser().read_text())
    spawn = data["spawn"]
    return AicLocations(
        spawn=Spawn(
            path=spawn["path"],
            translate=_xyz(spawn["position"]),
            low=_xyz(spawn["low"]),
            high=_xyz(spawn["high"]),
            yaw_deg=float(spawn["yaw_deg"]),
        ),
        locations={name: Location(*map(float, xyzw)) for name, xyzw in data["locations"].items()},
    )


# The default file's, read once.
AIC_LOCATIONS = load_aic_locations()
