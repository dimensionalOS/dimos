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

"""The robot API's camera geometry: pixels to a plane, points to pixels, camera models as data.

A camera is the localize rig's ``CameraView``: its ``CameraInfo`` (the calibration the
connection publishes) posed in the world. RobotUseModule and the agent's code cell share
these helpers, so a cell computes ``robot.to_pixel`` and ``robot.to_world`` itself from camera
models it fetched once, with the same results as the module, instead of one robot call per point.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.agents.robot_use import types as api
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.perception.camera_view import CameraView

FloatArray = NDArray[np.float64]

#: The horizontal plane's normal.
UP = np.array([0.0, 0.0, 1.0])


def as_xyz(value: Any, name: str) -> FloatArray:
    """A world point from ``[x, y, z]`` or anything with a ``center`` or ``xyz``."""
    if hasattr(value, "center"):
        value = value.center
    elif hasattr(value, "xyz"):
        value = value.xyz
    array = np.asarray(value, dtype=float).reshape(-1)
    if array.shape != (3,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must be [x, y, z] in metres, got {value!r}")
    return array


def to_world(camera: CameraView, uv: Any, height: float) -> api.Spot | FloatArray:
    """Where a pixel's ray meets the horizontal plane at ``height``.

    One pixel gives a Spot. An (N, 2) array gives an (N, 3) array, NaN where a ray misses.

    Raises:
        api.NotFound: One pixel whose ray does not reach the plane.
    """
    pixels = np.asarray(uv, dtype=float)
    points = camera.on_plane(np.atleast_2d(pixels), [0.0, 0.0, height], UP)
    if pixels.ndim == 2:
        return np.asarray(points, dtype=np.float64)
    if not np.all(np.isfinite(points[0])):
        raise api.NotFound("that pixel's ray does not reach the plane")
    return api.Spot(xyz=[round(float(v), 4) for v in points[0]], source=f"plane z={height:.3f}")


def to_pixel(camera: CameraView, xyz: Any) -> list[float] | FloatArray | None:
    """Pixel ``[u, v]`` of a world point (None when not in the picture).

    An (N, 3) array of points gives an (N, 2) array, NaN where a point is not in view.
    """
    points = np.asarray(xyz, dtype=float) if not hasattr(xyz, "center") else None
    if points is not None and points.ndim == 2:
        uv, depth = camera.project(points)
        uv = uv.astype(float)
        uv[~((depth > 0) & camera.in_image(uv))] = np.nan
        return np.asarray(uv, dtype=np.float64)
    uv, depth = camera.project(as_xyz(xyz, "xyz")[None])
    if depth[0] <= 0 or not camera.in_image(uv)[0]:
        return None
    return [round(float(v), 1) for v in uv[0]]


def camera_data(camera: CameraView) -> dict[str, Any]:
    """A camera model as plain data, for the robot pipe: its calibration and its pose."""
    info = camera.info
    return {
        "name": camera.name,
        "frame": info.frame_id,
        "K": camera.K.tolist(),
        "D": [float(v) for v in (info.D or [])],
        "distortion_model": info.distortion_model,
        "size": [camera.width, camera.height],
        "pose": camera.world_from_optical.tolist(),
    }


def camera_from_data(data: dict[str, Any]) -> CameraView:
    """The camera model :func:`camera_data` describes."""
    width, height = data["size"]
    info = CameraInfo(
        height=int(height),
        width=int(width),
        distortion_model=str(data.get("distortion_model") or "plumb_bob"),
        D=[float(v) for v in data.get("D") or []],
        K=[float(v) for v in np.asarray(data["K"], dtype=np.float64).reshape(-1)],
        frame_id=str(data.get("frame") or data["name"]),
    )
    return CameraView(info, np.asarray(data["pose"], dtype=np.float64), str(data["name"]))
