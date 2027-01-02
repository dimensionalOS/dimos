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

"""An AIC scene's spawn, named locations and walk transform, read from a TOML file: pim_aic_locations.toml (Pim's AIC, the default scene), pim_aic_upgraded_locations.toml (its upgrade, with traffic) or aic_loop_locations.toml (our v3966 scene), beside this module."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.deeprobotics.m20.sim2.scenes.spawn import Spawn

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

# Pim's AIC, the default scene.
AIC_LOCATIONS_FILE = Path(__file__).with_name("pim_aic_locations.toml")
# Pim's upgraded AIC, with its traffic.
PIM_AIC_UPGRADED_LOCATIONS_FILE = Path(__file__).with_name("pim_aic_upgraded_locations.toml")
# Our AIC loop scene, version 3966.
AIC_LOOP_V3966_LOCATIONS_FILE = Path(__file__).with_name("aic_loop_locations.toml")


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
    """Where the robot spawns, the named locations (the patrol's stops, the charger) the premap carries, and the 4x4 that moves the recording's walk into the scene's frame."""

    spawn: Spawn
    locations: dict[str, Location]
    walk_to_scene: NDArray[np.float64]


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
        # A scene built in the recording's own frame has no [walk] section.
        walk_to_scene=np.asarray(data.get("walk", {}).get("to_scene", np.eye(4)), dtype=np.float64),
    )


def walk_in_scene(trajectory: Path, walk_to_scene: NDArray[np.float64]) -> NDArray[np.float64]:
    """The recording's camera poses in ``trajectory`` (its T_map_cam, N 4x4), moved into a scene's frame."""
    return np.asarray(
        np.einsum("ij,njk->nik", walk_to_scene, np.load(trajectory)["T_map_cam"]), dtype=np.float64
    )


# The default file's, read once.
AIC_LOCATIONS = load_aic_locations()
