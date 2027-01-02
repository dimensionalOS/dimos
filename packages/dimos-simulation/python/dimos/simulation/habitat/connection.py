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

"""Twist-driven Habitat robot connection: RGB-D, pose and a world-frame scan."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

from pydantic import Field

import dimos
from dimos.core.native_module import (
    LogFormat,
    NativeModule,
    NativeModuleConfig,
    prebuilt_native_dir,
)
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.simulation.habitat.constants import HABITAT_ROOT, HM3D_EXAMPLE_DATASET_CONFIG
from dimos.simulation.habitat.server import HabitatProp, HabitatServer


def _default_scene_dataset_config(config: dict[str, Any]) -> str:
    dataset = HM3D_EXAMPLE_DATASET_CONFIG.relative_to(HABITAT_ROOT)
    executable = Path(config["executable"])
    if config["source_dir"] is None:
        executable = executable.absolute()
    elif prebuilt_native_dir() is not None:
        # The prebuilt launcher runs from the directory containing its data folder.
        return str(dataset)
    return str(executable.parent / dataset)


# The wrapper that install.sh writes starts the file this variable names.
SERVER_VARIABLE = "DIMOS_HABITAT_SERVER"


def _server_env() -> dict[str, str]:
    # server.py runs in Habitat's own Python and imports the generated messages and the SDK from here.
    return {
        "DIMOS_PATH": os.pathsep.join(dimos.__path__),
        SERVER_VARIABLE: str(Path(__file__).with_name("server.py")),
    }


class HabitatConnectionConfig(NativeModuleConfig):
    """Scene and camera settings for the Habitat native process."""

    # habitat-sim is python 3.9 conda-only, so it runs in its own env under
    # target/habitat (outside the package tree); the wrapper is the build sentinel.
    source_dir: str | None = "packages/dimos-simulation/python/dimos/simulation/habitat/nix"
    executable: str = "../../../../../../../target/habitat/habitat-server"
    build_command: str | None = "nix develop path:. -c ./install.sh"
    stdin_config: bool = True
    log_format: LogFormat = LogFormat.TEXT
    extra_env: dict[str, str] = Field(default_factory=_server_env)

    # Annotated HM3D house, no Matterport credentials needed.
    scene_dataset_config: str = Field(default_factory=_default_scene_dataset_config)
    scene_id: str = "00861-GLAQ4DNUx5U"
    # ROS yaw, +left. 90 faces into the room in the default scene.
    start_yaw_deg: float = 90.0
    start_position_ros: tuple[float, float, float] | None = None

    # Defaults are Go2-ish, not GOAT-Bench's 1.41 m Stretch.
    width: int = 640
    height: int = 360
    hfov_deg: float = Field(default=90.0, gt=0.0, lt=180.0)
    camera_height_m: float = Field(default=0.45, gt=0.0)
    max_depth_m: float = Field(default=5.0, gt=0.0)

    sim_rate_hz: float = Field(default=10.0, gt=0.0)
    # Zero the command when stale, like the real connections.
    cmd_vel_timeout_s: float = Field(default=0.2, gt=0.0)
    # Subsample depth before unprojection; 2 is 4x fewer points.
    scan_stride: int = Field(default=2, ge=1)
    seed: int = 0
    publish_semantic: bool = False
    # Visible annotated instances as world-frame boxes (semantic ids + depth).
    publish_objects: bool = False
    objects_hz: float = Field(default=1.0, gt=0.0)
    # Static models placed in the scene.
    props: tuple[HabitatProp, ...] = ()
    # Unprojection is the frame's main cost; off for teleop-only stacks.
    publish_scan: bool = True
    # "world" pre-registers the scan for VoxelGridMapper; "camera_optical" lets
    # RayTracingVoxelMap register it via tf.
    scan_frame: str = "world"


class HabitatConnection(NativeModule):
    """Drive a Habitat scene with Twist; publish what a depth robot would see."""

    config: HabitatConnectionConfig
    process_class = HabitatServer

    cmd_vel: In[Twist]

    color_image: Out[Image]
    depth_image: Out[Image]
    camera_info: Out[CameraInfo]
    registered_scan: Out[PointCloud2]
    odometry: Out[Odometry]
    tf: Out[TFMessage]
    semantic_image: Out[Image]
    objects: Out[Detection3DArray]

    def _maybe_build(self) -> None:
        # An older wrapper holds the path that server.py had when it was built, and starts
        # nothing after the file has moved. Without the wrapper the build runs again. It
        # keeps the environment and the scenes.
        wrapper = Path(self._executable)
        if (
            self.config.build_command is not None
            and self.config.prebuilt_executable() is None
            and wrapper.is_file()
            and SERVER_VARIABLE.encode() not in wrapper.read_bytes()
        ):
            wrapper.unlink()
        super()._maybe_build()
