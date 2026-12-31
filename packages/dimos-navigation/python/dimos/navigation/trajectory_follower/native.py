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

"""The trajectory follower, running the hinted law off a locally held path at a steady rate."""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import model_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import IO, In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.navigation import spec
from dimos.navigation.embodiment.base import Embodiment


class TrajectoryFollowerNativeConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-navigation/crates/dimos-trajectory-follower"
    executable: str = "result/bin/trajectory_follower"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-trajectory-follower"
    stdin_config: bool = True
    # argv is ignored by the rust side, which reads stdin; keeping a thirty-field
    # object out of it leaves `ps` readable.
    cli_exclude: frozenset[str] = frozenset({"embodiment"})

    # Every field below crosses to the Rust struct verbatim, since a native
    # config has no Rust-side defaults.
    control_frequency: float = 10.0
    goal_tolerance: float = 0.20  # planar distance that counts as arrival in meters
    goal_yaw_tolerance: float = 0.15  # arrival heading error on a goal with a heading in radians
    embodiment: Embodiment
    # The pose is the path.frame_id to base_frame edge on tf, read each tick.
    base_frame: str = "base_link"
    # The deadman zeroes the twist once the held path is this old. It must clear the ~1 Hz replan cadence.
    max_path_age_s: float = 2.5
    # The slowest intended ground speed driven, short of a stop (m/s). Unset, it is the
    # embodiment's min_speed, the slowest the planner's governor asks for.
    min_walk_speed: float | None = None
    # How close to a turn's spot, or to a stop the walk floor would overshoot, counts as there (m).
    # Unset, it is how far the body coasts from min_walk_speed, and never under its precision.
    stop_radius: float | None = None

    @model_validator(mode="after")
    def _defaults_from_body(self) -> TrajectoryFollowerNativeConfig:
        if self.min_walk_speed is None:
            self.min_walk_speed = self.embodiment.min_speed
        if self.stop_radius is None:
            body = self.embodiment
            self.stop_radius = max(body.precision, body.coast(self.min_walk_speed))
        if self.stop_radius >= self.goal_tolerance:
            raise ValueError(
                f"stop_radius {self.stop_radius:.3f} m must be under goal_tolerance "
                f"{self.goal_tolerance:.3f} m, or the body stops short of a goal it never reaches"
            )
        return self


class TrajectoryFollowerNative(NativeModule, spec.TrajectoryFollower):
    """Track the planned path; stop and latch goal_reached on arrival."""

    config: TrajectoryFollowerNativeConfig

    path: In[Path]
    tf: IO[TFMessage]  # IO, not In: see planner_native.py

    nav_cmd_vel: Out[Twist]
    goal_reached: Out[Bool]


if TYPE_CHECKING:
    TrajectoryFollowerNative()
