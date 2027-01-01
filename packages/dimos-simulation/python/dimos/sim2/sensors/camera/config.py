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

"""Camera device parameters in optical coordinates: +X right, +Y down, +Z forward."""

from dataclasses import dataclass
import math
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import sensor_model
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


@dataclass(frozen=True)
class CameraConfig:
    frame_id: str
    hz: float = 15
    width: int = 320
    height: int = 240
    fx: float = 188.36
    fy: float = 188.36
    cx: float = 160
    cy: float = 120
    min_depth_m: float = 0.0
    # Accept every finite float32 depth while keeping the blueprint JSON-serializable.
    max_depth_m: float = float(np.finfo(np.float32).max)
    # What the camera has. A missing image is neither rendered nor published.
    color: bool = True
    depth: bool = True
    stamp_tolerance: float | None = None

    def __post_init__(self) -> None:
        if not 0 <= self.min_depth_m < self.max_depth_m:
            raise ValueError("invalid camera depth range")
        if not (self.color or self.depth):
            raise ValueError("a camera has color, depth or both")
        if min(self.width, self.height, self.fx, self.fy, self.hz) <= 0 or not all(
            map(math.isfinite, (self.fx, self.fy, self.cx, self.cy, self.hz))
        ):
            raise ValueError("invalid camera intrinsics/rate")


class CameraRenderer(Protocol):
    """One scene, many camera views, called only on the rendering owner thread.

    Load scene resources once; share native contexts between compatible views.
    A render call applies one complete acquisition to every requested camera.
    Results are keyed by camera frame ID: RGB uint8 (H, W, 3), optical-axis
    depth float32 (H, W) in metres. Arrays must survive subsequent render calls.
    An image a camera does not have is not read: a renderer may leave it empty.
    Unsupported projections must fail at load, never silently change intrinsics.
    """

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None: ...
    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]: ...
    def close(self) -> None: ...


def camera_usd(camera: CameraConfig) -> str:
    """Camera description in the same optical frame as Image and CameraInfo."""
    pxr = load_pxr()
    model = sensor_model("camera", camera.frame_id)
    layer = layer_from(pxr, model.usd, "camera", None)
    stage = pxr.Usd.Stage.Open(layer)
    path = "/" + model.root_link
    optics = pxr.UsdGeom.Camera.Define(stage, path + "/optics")
    optics.GetPrim().SetDisplayName(camera.frame_id + "/optics")
    # USD cameras look down -Z with +Y up; DimOS optical coordinates are +Z, -Y.
    optics.AddRotateXOp().Set(180.0)
    focal = 20.0
    optics.CreateFocalLengthAttr(focal)
    optics.CreateHorizontalApertureAttr(focal * camera.width / camera.fx)
    optics.CreateVerticalApertureAttr(focal * camera.height / camera.fy)
    optics.CreateHorizontalApertureOffsetAttr(focal * (camera.cx - camera.width / 2) / camera.fx)
    optics.CreateVerticalApertureOffsetAttr(focal * (camera.height / 2 - camera.cy) / camera.fy)
    return str(layer.ExportToString())
