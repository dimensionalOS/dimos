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

"""sim2's camera renderer as a native module: the Rust sim2_camera binary reads WorldState and publishes H.264 directly, no Python pixel relay. NOT YET verified end to end (no GPU/display here): do not delete UsdcamRenderer/CameraRenderModule until this is checked against their output for a fixed pose."""

from __future__ import annotations

from typing import Any

import numpy as np

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer, _Mount

# Identity 4x4, row-major, flattened: a world-mounted camera's mount_offset default.
_IDENTITY_4X4 = tuple(float(x) for x in np.eye(4).flatten())


class NativeCameraConfig(NativeModuleConfig):
    """Every field here is set by staged_camera_config(), not by hand."""

    source_dir: str | None = "packages/dimos-simulation/crates/dimos-sim2-camera"
    executable: str = "target/debug/sim2_camera"
    build_command: str | None = "cargo build -p dimos-sim2-camera"
    stdin_config: bool = True

    usd: str = ""
    bodies: list[str] = []
    hidden: list[int] = []
    frame_id: str = ""
    width: int = 0
    height: int = 0
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    hz: float = 0.0
    # -1 for a world-mounted camera, else an index into `bodies`.
    mount_body: int = -1
    mount_offset: tuple[float, ...] = _IDENTITY_4X4
    # usdcam's cache cap, GB; 0 keeps usdcam's own default.
    cache_max_gb: float = 0.0
    # "" tries NVENC, then VideoToolbox, then libx264, in that order.
    h264_encoder: str = ""
    # 0 scales the real Rockchip encoder's bitrate to this stream's size and rate.
    h264_bitrate_bps: int = 0
    h264_gop: int = 0
    h264_threads: int = 0
    h264_preset: str = "veryfast"
    h264_nvenc_preset: str = "p1"
    h264_low_latency: bool = True
    h264_peak_bitrate_ratio: float = 1.25


class NativeCamera(NativeModule):
    """One camera's sim2 twin, fully in the Rust process: no raw frames cross into Python."""

    config: NativeCameraConfig
    observations: In[WorldState]
    color_image: Out[CompressedVideo]
    camera_info: Out[CameraInfo]


def staged_camera_config(
    scene: UsdModel,
    camera: CameraConfig,
    *,
    environment: str | None = None,
    hide_camera_bodies: bool = True,
) -> dict[str, Any]:
    """The NativeCameraConfig fields UsdcamRenderer's own USD staging already computes for one camera, reused as is."""
    renderer = UsdcamRenderer(environment=environment, hide_camera_bodies=hide_camera_bodies)
    usd, bodies, mounts = renderer._stage(scene, (camera,))
    mount: _Mount = mounts[0]
    offset = tuple(float(x) for x in np.asarray(mount.offset, dtype=float).flatten())
    if len(offset) != 16:
        raise ValueError("a camera's mount offset must be a 4x4 matrix")
    return {
        "usd": str(usd),
        "bodies": list(bodies),
        "hidden": sorted({mount.body}) if hide_camera_bodies and mount.body is not None else [],
        "frame_id": camera.frame_id,
        "width": camera.width,
        "height": camera.height,
        "fx": camera.fx,
        "fy": camera.fy,
        "cx": camera.cx,
        "cy": camera.cy,
        "hz": camera.hz,
        "mount_body": -1 if mount.body is None else mount.body,
        "mount_offset": offset,
    }


def native_camera_blueprint(
    scene: UsdModel,
    camera: CameraConfig,
    *,
    environment: str | None = None,
    **h264: Any,
) -> Any:
    """NativeCamera.blueprint(...) staged for one camera in scene; h264 overrides any NativeCameraConfig H.264 field."""
    staged = staged_camera_config(scene, camera, environment=environment)
    return NativeCamera.blueprint(**staged, **h264)
