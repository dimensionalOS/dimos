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

"""A third-person chase camera, as a game's: behind and above a robot, looking at it, swinging round it to a clear line of sight when something still (a tree, a wall) blocks it; the native camera (./rust/src/chase.rs) moves it each frame it draws."""

from typing import Any

from pydantic import model_validator

from dimos.packages.sim2.modules.camera.module import SimCamera, SimCameraConfig, _camera_usd


class ChaseCameraConfig(SimCameraConfig):
    # The body or site it follows, the robot's base link (e.g. "robot/base_link"): it sits behind that frame's heading.
    target: str
    # Meters behind the robot: an M20 (~1 m long) about a fifth of a 60° frame's width, with the street around it in view.
    distance_m: float = 4.0
    # Closest it pulls in when no swing at distance_m sees the robot.
    min_distance_m: float = 1.5
    # Its eye above the target's origin: a person's, walking behind it.
    height_m: float = 1.6
    # The point it looks at above the target's origin: the base link itself, the body's middle.
    look_height_m: float = 0.0
    # Seconds it takes to settle (within 2%) on where the robot went: about a stride, so the gait's bob is smoothed out and the robot stays near the middle of the frame.
    follow_settle_s: float = 0.5
    # Seconds it takes to settle on the robot's height: several M20 strides (each ~0.5 s), so the gait's bob averages out and the frame does not bounce.
    height_settle_s: float = 2.0
    # Seconds a swing round the robot (and a pull in) takes to settle: slow enough to read as a camera move, not a cut; it also follows the robot's turns this way. Once straight behind has been clear this long it swings back there.
    swing_settle_s: float = 2.0
    # Seconds its line of sight may be blocked before it swings: a pole or a passing trunk is gone sooner.
    patience_s: float = 0.5
    # Meters a line of sight must reach past the eye, and the spacing of the spots it searches (so a chosen spot has this much room either side of a blocker).
    clearance_m: float = 0.3
    # The geom groups that block its line of sight: the lidar's, the scene's collision shapes (walls, trunks; what the camera draws is USD, not these groups, and foliage has no shape).
    geom_groups: tuple[int, ...] = (0, 3)
    # A wide view of the street around the robot.
    width: int = 960
    height: int = 540
    fovy: float = 50.0
    rate_hz: float = 15.0

    # Its body has no housing: it never draws from its mount, so it takes no room there and is in nothing's way.
    @model_validator(mode="before")
    @classmethod
    def _no_housing(cls, data: Any) -> Any:
        if isinstance(data, dict) and data.get("usd") is None:
            fields = cls.model_fields

            def value(name: str) -> Any:
                return data.get(name, fields[name].default)

            aspect = value("width") / value("height")
            usd = _camera_usd(
                value("mass_kg"), tuple(value("size_m")), value("fovy"), aspect, housing=False
            )
            data = {**data, "usd": usd}
        return data

    @model_validator(mode="after")
    def _distances(self) -> "ChaseCameraConfig":
        if not 0 < self.min_distance_m <= self.distance_m:
            raise ValueError("a chase camera needs 0 < min_distance_m <= distance_m")
        if (
            min(self.follow_settle_s, self.height_settle_s, self.swing_settle_s, self.clearance_m)
            <= 0
        ):
            raise ValueError("a chase camera's settle times and clearance must be positive")
        return self

    def to_config_dict(self) -> dict[str, Any]:
        config = super().to_config_dict()
        config["camera"]["chase"] = {
            "target": self.target,
            "distance": self.distance_m,
            "min_distance": self.min_distance_m,
            "height": self.height_m,
            "look_height": self.look_height_m,
            "follow_settle": self.follow_settle_s,
            "height_settle": self.height_settle_s,
            "swing_settle": self.swing_settle_s,
            "patience": self.patience_s,
            "clearance": self.clearance_m,
            "geom_groups": list(self.geom_groups),
        }
        return config


class ChaseCamera(SimCamera):
    """A SimCamera on any still mount, the scene's root say (it never draws from there, and hides nothing of the robot it follows) that draws a robot from behind as it moves, in its own process; its line of sight is kept through the world's still geometry (traffic and the robot pass in front without a swing). Its images' frame_id names its mount's optical frame, not where it drew from."""

    config: ChaseCameraConfig
