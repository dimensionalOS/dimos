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

"""Camera device parameters; intrinsics in optical coordinates: +X right, +Y down, +Z forward."""

from dataclasses import dataclass
import math
import re
from typing import Any, Literal, Protocol

import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.hardware.sensors.camera.spec import OPTICAL_ROTATION
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.model import sensor_model
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# The ROS optical axes (+Z forward, +Y down) as columns in the USD camera's (looks down -Z, +Y up).
USD_FROM_OPTICAL = np.diag([1.0, -1.0, -1.0])
# A USD camera's axes as columns in a frame of each of Isaac Sim's camera_axes; "world" is +X forward, +Z up.
MOUNT_FROM_USD: dict[str, NDArray[np.float64]] = {
    "usd": np.eye(3),
    "ros": USD_FROM_OPTICAL.T,
    "world": Rotation.from_quat(
        [OPTICAL_ROTATION.x, OPTICAL_ROTATION.y, OPTICAL_ROTATION.z, OPTICAL_ROTATION.w]
    ).as_matrix()
    @ USD_FROM_OPTICAL.T,
}
# The number of coefficients each CameraInfo distortion model has.
_DISTORTION_COEFFICIENTS = {"plumb_bob": 5, "equidistant": 4}
# The tf role of each camera device's USD Camera prim, the frame its renderer draws from.
USD_CAMERA = "usd_camera"


@dataclass(frozen=True)
class CameraConfig:
    # The ROS optical frame (+Z forward, +Y down) images and CameraInfo are stamped with, as the real driver names it.
    frame_id: str
    # Frames per second, a common RGB-D camera rate: match the real camera's.
    hz: float = 15
    # Pixels across and down: small so several cameras render in real time; raise them for detail.
    width: int = 320
    height: int = 240
    # Focal lengths in pixels: a 65 degree vertical field of view at 240 rows (81 degrees across), a typical depth camera's; use the real camera's calibration.
    fx: float = 188.36
    fy: float = 188.36
    # The principal point: the centre of a 320 x 240 image; change it with the size or to the real camera's calibration.
    cx: float = 160
    cy: float = 120
    # CameraInfo's lens model (ROS names): "plumb_bob" (k1 k2 p1 p2 k3) or "equidistant" (a fisheye's k1..k4); none by default, set them to the real camera's calibration.
    distortion_model: str = "plumb_bob"
    distortion: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    # Nearest depth published, in metres (0: every return): raise it to the real sensor's minimum range.
    min_depth_m: float = 0.0
    # Accept every finite float32 depth while keeping the blueprint JSON-serializable.
    max_depth_m: float = float(np.finfo(np.float32).max)
    # What the camera has. A missing image is neither rendered nor published.
    color: bool = True
    depth: bool = True
    # Seconds a frame may be older than its pose and still be sent; None allows one period (1 / hz). Raise it for a slow renderer whose late frames are still wanted.
    stamp_tolerance: float | None = None
    # Filament's headlight strength for color in a scene with no authored light: lower it if such scenes look washed out, raise it if they look dark.
    headlight_intensity: float = 40000
    # The axes of the frame the camera mounts on (Isaac Sim's camera_axes): "world" (+X forward, +Z up), "ros" (+Z forward, +Y down) or "usd" (-Z forward, +Y up).
    mount_axes: Literal["world", "ros", "usd"] = "world"
    # The tf frame of the USD Camera prim (looks down -Z, +Y up) a renderer draws from; its device sets it.
    usd_frame_id: str = ""
    # Look settings its USD Camera prim declares (dimos:look:<name>, as a stage's RenderSettings has them) for a renderer that reads them: e.g. ("contactShadow", 0.0) for a camera that sees its own robot's body.
    look: tuple[tuple[str, float], ...] = ()

    def __post_init__(self) -> None:
        if not 0 <= self.min_depth_m < self.max_depth_m:
            raise ValueError("invalid camera depth range")
        if not (self.color or self.depth):
            raise ValueError("a camera has color, depth or both")
        if min(self.width, self.height, self.fx, self.fy, self.hz) <= 0 or not all(
            map(math.isfinite, (self.fx, self.fy, self.cx, self.cy, self.hz))
        ):
            raise ValueError("invalid camera intrinsics/rate")
        if len(self.distortion) != _DISTORTION_COEFFICIENTS.get(self.distortion_model):
            raise ValueError(
                f"camera distortion is one of {_DISTORTION_COEFFICIENTS} (model: coefficients), "
                f"got {self.distortion_model} with {len(self.distortion)}"
            )
        if self.mount_axes not in MOUNT_FROM_USD:
            raise ValueError(f"mount_axes is one of {sorted(MOUNT_FROM_USD)}")
        if self.frame_id == USD_CAMERA:
            raise ValueError(f"{USD_CAMERA!r} names the USD Camera prim, not the optical frame")


# The empty images a renderer returns for an image a camera lacks; every color and depth image has their per-pixel shape and dtype.
NO_COLOR: NDArray[np.uint8] = np.empty((0, 0, 3), dtype=np.uint8)
NO_DEPTH: NDArray[np.float32] = np.empty((0, 0), dtype=np.float32)


class CameraRenderer(Protocol):
    """One scene, many camera views, called only on the rendering owner thread.

    Load scene resources once; share native contexts between compatible views.
    A render call applies one complete acquisition to every requested camera.
    Each camera is drawn from its ``usd_frame_id``, a USD Camera prim's frame
    (looks down -Z, +Y up). Results are keyed by camera frame ID: RGB uint8 (H, W, 3), optical-axis
    depth float32 (H, W) in metres. Arrays must survive subsequent render calls.
    An image a camera does not have is not read: a renderer may leave it empty.
    Unsupported projections must fail at load, never silently change intrinsics;
    a renderer without lens distortion draws the pinhole of the same intrinsics
    (its render module's camera_info then says so: CameraRenderConfig.draws_distortion).
    A renderer may also have ``build()``, which its render module calls in its build step, before start.
    A renderer whose ``pipelined`` is True hands back, from each render, the images of the render call before it
    (nothing from the first), and its module stamps them with that call's sample.
    """

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None: ...
    def render(
        self, sample: WorldState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]: ...
    def close(self) -> None: ...


def camera_usd(camera: CameraConfig) -> str:
    """As Isaac Sim mounts a camera: camera_link on the mount, its UsdGeom.Camera ``usd_camera`` (looks down -Z, +Y up) turned from the mount's axes, and below that the ROS optical frame ``frame_id``."""
    pxr = load_pxr()
    model = sensor_model(_CAMERA_ROOT, _CAMERA_LINK)
    layer = layer_from(pxr, model.usd, "camera", None)
    stage = pxr.Usd.Stage.Open(layer)
    path = "/" + model.root_link
    optics = pxr.UsdGeom.Camera.Define(stage, f"{path}/{USD_CAMERA}")
    optics.GetPrim().SetDisplayName(camera.frame_id + "/" + USD_CAMERA)
    _orient(pxr, optics, MOUNT_FROM_USD[camera.mount_axes])
    for name, value in camera.look:
        optics.GetPrim().CreateAttribute(
            f"{LOOK_NAMESPACE}{name}", pxr.Sdf.ValueTypeNames.Float, custom=True
        ).Set(value)
    # Lengths in pixels (only the ratios set the view): focal length fx, so the film is as wide as the image.
    focal = camera.fx
    optics.CreateFocalLengthAttr(focal)
    optics.CreateHorizontalApertureAttr(focal * camera.width / camera.fx)
    optics.CreateVerticalApertureAttr(focal * camera.height / camera.fy)
    # The offset moves the film's center, toward +X right and +Y up, away from the principal point.
    optics.CreateHorizontalApertureOffsetAttr(focal * (camera.width / 2 - camera.cx) / camera.fx)
    optics.CreateVerticalApertureOffsetAttr(focal * (camera.cy - camera.height / 2) / camera.fy)
    optical = pxr.UsdGeom.Xform.Define(
        stage, f"{path}/{USD_CAMERA}/{pxr.Tf.MakeValidIdentifier(camera.frame_id)}"
    )
    _orient(pxr, optical, USD_FROM_OPTICAL)
    return str(layer.ExportToString())


# The namespace of a look setting on a USD Camera prim or a stage's RenderSettings.
LOOK_NAMESPACE = "dimos:look:"

# The prims camera_usd makes above the optical frame: the hardware root and the body it mounts by.
_CAMERA_ROOT, _CAMERA_LINK = "camera", "camera_link"


def check_device_frame(frame_id: str) -> None:
    """Refuse an optical frame name a camera device cannot use as a tf role: one of its own prims' names, or not a USD identifier."""
    if frame_id in (_CAMERA_ROOT, _CAMERA_LINK, USD_CAMERA):
        raise ValueError(f"camera frame_id {frame_id!r} names one of the camera's own prims")
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", frame_id):
        raise ValueError(
            f"camera frame_id {frame_id!r} must be a USD identifier (letters, digits and _)"
        )


def camera_frames(camera: CameraConfig) -> dict[str, str]:
    """camera_usd's tf roles: the optical frame (``frame_id``) and the USD Camera prim (``usd_camera``)."""
    pxr = load_pxr()
    lens = f"{_CAMERA_ROOT}/{_CAMERA_LINK}/{USD_CAMERA}"
    return {
        camera.frame_id: f"{lens}/{pxr.Tf.MakeValidIdentifier(camera.frame_id)}",
        USD_CAMERA: lens,
    }


def _orient(pxr: Any, prim: Any, rotation: NDArray[np.float64]) -> None:
    """Give ``prim`` the rotation whose columns are its axes in its parent's."""
    w, x, y, z = Rotation.from_matrix(rotation).as_quat(scalar_first=True)
    prim.AddOrientOp(pxr.UsdGeom.XformOp.PrecisionDouble).Set(pxr.Gf.Quatd(w, x, y, z))
