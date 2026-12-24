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

"""The M20 dock detector: the charging dock's two reflector posts in the front Airy's sweeps -> ``dock_pose``.

The vendor's reflective_column_node, in Rust (``src/dock/detector.rs`` of the crate dimos-m20-controller, tunables in its ``m20_controller.toml``
``[dock.detector]``), and charge_manager's obstacle check (``rust/src/dock/obstacle.rs``) on both Airys while the
controller's ``dock_state`` opens it, with the controller's ``body_height`` -> ``dock_obstacle``. It reads the vendor's
``charge_manager.toml`` on NOS and publishes its text on ``charge_manager_config`` for the controller. It runs next to
the lidars (NOS) so full sweeps never reach the controller's board.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

from pydantic import Field

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.m20.utils.usd import M20_MOUNTS, airy_frame, mount_pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String


class M20DockDetectorConfig(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-m20/crates/dimos-m20-controller"
    executable: str = "result/bin/m20_dock_detector_module"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-m20-controller"
    stdin_config: bool = True
    base_fields: frozenset[str] = frozenset({"frame_id"})

    # the sweeps searched (the lidar stream carries both Airys, each in its own frame) and that lidar's mount
    lidar_frame_id: str = Field(default_factory=lambda: airy_frame(M20_MOUNTS.front_lidar))
    mount_xyz: tuple[float, float, float] = Field(
        default_factory=lambda: mount_pose(M20_MOUNTS.front_lidar)[0]
    )
    mount_rpy: tuple[float, float, float] = Field(
        default_factory=lambda: mount_pose(M20_MOUNTS.front_lidar)[1]
    )
    # the rear Airy's sweeps (the obstacle check looks back with them) and its mount
    rear_lidar_frame_id: str = Field(default_factory=lambda: airy_frame(M20_MOUNTS.rear_lidar))
    rear_mount_xyz: tuple[float, float, float] = Field(
        default_factory=lambda: mount_pose(M20_MOUNTS.rear_lidar)[0]
    )
    rear_mount_rpy: tuple[float, float, float] = Field(
        default_factory=lambda: mount_pose(M20_MOUNTS.rear_lidar)[1]
    )
    # an m20_controller.toml path for [dock.detector] ("" = the one built in)
    controller_config: str = ""
    # the vendor's charge_manager.toml (on NOS)
    charge_manager_toml: str = "/opt/robot/share/charge_manager/config/charge_manager.toml"
    # dock_pose's frame
    frame_id: str = "base_link"

    def to_config_dict(self) -> dict[str, Any]:
        config = super().to_config_dict()
        # JSON arrays, as the rust [f64; 3] reads them
        config["mount_xyz"], config["mount_rpy"] = list(self.mount_xyz), list(self.mount_rpy)
        config["rear_mount_xyz"] = list(self.rear_mount_xyz)
        config["rear_mount_rpy"] = list(self.rear_mount_rpy)
        return config


class M20DockDetector(NativeModule):
    """The dock's pose in base_link (posts' midpoint, outward axis as yaw) for every front-lidar sweep that sees it."""

    config: M20DockDetectorConfig

    lidar: In[PointCloud2]
    dock_state: In[String]
    body_height: In[Float32]
    dock_pose: Out[PoseStamped]
    dock_obstacle: Out[Float32]
    charge_manager_config: Out[String]


if TYPE_CHECKING:
    M20DockDetector()
