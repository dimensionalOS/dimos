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

"""Fuse a synced depth walk into one colored mesh and the camera trajectory.

Sync poses are camera-to-world. Open3D integrates with the world-to-camera
matrix, so each pose is inverted. Depth is millimeters. Color is a different
image from depth: each depth pixel is projected with the depth intrinsics,
moved into the color camera by the two extrinsics, and sampled there. There
is no distance window: every selected frame updates one volume.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray
import open3d as o3d  # type: ignore[import-untyped]

from dimos.mapping.metric.sync import SceneSync, SyncedFrame

VOXEL_LENGTH_M = 0.05
_SDF_TRUNC_VOXELS = 4
MIN_DEPTH_M = 0.4
DEPTH_TRUNC_M = 5.0
# ScanNet frames are 30 Hz. Every sixth frame is 5 Hz.
FIVE_HZ_STRIDE = 6


@dataclass(frozen=True)
class FusedSurface:
    """One TSDF mesh and the translations of the frames that built it."""

    vertices: NDArray[np.float64]
    triangles: NDArray[np.int32]
    trajectory: NDArray[np.float64]
    colors: NDArray[np.float64]


def fuse_surface(
    scene: SceneSync,
    *,
    stride: int = 1,
    voxel_length_m: float = VOXEL_LENGTH_M,
    progress: Callable[[int, int], None] | None = None,
) -> FusedSurface:
    """Fuse ``scene.frames[::stride]`` into one mesh."""
    if stride < 1:
        raise ValueError("stride must be at least 1")
    frames = scene.frames[::stride]
    if not frames:
        raise ValueError("no frames to fuse")

    volume = o3d.pipelines.integration.ScalableTSDFVolume(
        voxel_length=voxel_length_m,
        sdf_trunc=_SDF_TRUNC_VOXELS * voxel_length_m,
        color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
    )
    trajectory = np.zeros((len(frames), 3), dtype=np.float64)
    for index, frame in enumerate(frames):
        depth_m = _depth_meters(scene, frame)
        color = color_on_depth(
            scene.color(frame).data,
            depth_m,
            scene.depth_intrinsic,
            scene.color_intrinsic,
            scene.depth_extrinsic,
            scene.color_extrinsic,
        )
        volume.integrate(
            _rgbd(depth_m, color),
            _intrinsic(scene.depth_intrinsic, depth_m.shape[1], depth_m.shape[0]),
            np.linalg.inv(frame.pose),
        )
        trajectory[index] = frame.pose[:3, 3]
        if progress is not None:
            progress(index + 1, len(frames))

    mesh = volume.extract_triangle_mesh()
    vertices = np.asarray(mesh.vertices, dtype=np.float64)
    colors = np.asarray(mesh.vertex_colors, dtype=np.float64)
    if colors.shape != (len(vertices), 3):
        raise RuntimeError("fused mesh has no vertex color")
    return FusedSurface(
        vertices=vertices,
        triangles=np.asarray(mesh.triangles, dtype=np.int32),
        trajectory=trajectory,
        colors=colors,
    )


def _depth_meters(scene: SceneSync, frame: SyncedFrame) -> NDArray[np.float32]:
    depth = scene.depth(frame).data.astype(np.float32) / 1000.0
    depth[(depth < MIN_DEPTH_M) | (depth > DEPTH_TRUNC_M)] = 0.0
    return depth


def color_on_depth(
    color_bgr: NDArray[np.uint8],
    depth_m: NDArray[np.float32],
    depth_intrinsic: NDArray[np.float64],
    color_intrinsic: NDArray[np.float64],
    depth_extrinsic: NDArray[np.float64] | None = None,
    color_extrinsic: NDArray[np.float64] | None = None,
) -> NDArray[np.uint8]:
    """RGB on the depth grid, sampled from the color camera.

    ``color_bgr`` is BGR, as ``SceneSync.color`` returns it. A depth pixel
    becomes a point with the depth intrinsics. Each extrinsic takes its camera
    into the shared pose frame, so the point in the color camera is
    ``inv(color_extrinsic) @ depth_extrinsic @ p``. The color intrinsics then
    pick the pixel. Depth at 0 stays black.
    """
    if depth_extrinsic is None:
        depth_extrinsic = np.eye(4, dtype=np.float64)
    if color_extrinsic is None:
        color_extrinsic = np.eye(4, dtype=np.float64)
    depth_to_color = np.linalg.inv(color_extrinsic) @ depth_extrinsic

    height, width = depth_m.shape
    us, vs = np.meshgrid(np.arange(width), np.arange(height))
    z = depth_m.astype(np.float64)
    valid = z > 0.0
    x = np.zeros_like(z)
    y = np.zeros_like(z)
    x[valid] = (us[valid] - depth_intrinsic[0, 2]) * z[valid] / depth_intrinsic[0, 0]
    y[valid] = (vs[valid] - depth_intrinsic[1, 2]) * z[valid] / depth_intrinsic[1, 1]
    points = np.stack((x, y, z, np.ones_like(z)), axis=-1)
    mapped = points @ depth_to_color.T
    z_color = mapped[..., 2]
    valid = valid & (z_color > 1e-6)
    u = np.zeros_like(z)
    v = np.zeros_like(z)
    u[valid] = (
        color_intrinsic[0, 0] * mapped[..., 0][valid] / z_color[valid] + color_intrinsic[0, 2]
    )
    v[valid] = (
        color_intrinsic[1, 1] * mapped[..., 1][valid] / z_color[valid] + color_intrinsic[1, 2]
    )
    ui = np.rint(u).astype(np.int32)
    vi = np.rint(v).astype(np.int32)
    color_h, color_w = color_bgr.shape[:2]
    inside = valid & (ui >= 0) & (ui < color_w) & (vi >= 0) & (vi < color_h)
    rgb = np.zeros((height, width, 3), dtype=np.uint8)
    picked = color_bgr[vi[inside], ui[inside]]
    rgb[inside, 0] = picked[:, 2]
    rgb[inside, 1] = picked[:, 1]
    rgb[inside, 2] = picked[:, 0]
    return rgb


def _rgbd(depth_m: NDArray[np.float32], color_rgb: NDArray[np.uint8]) -> o3d.geometry.RGBDImage:
    return o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(np.ascontiguousarray(color_rgb)),
        o3d.geometry.Image(np.ascontiguousarray(depth_m)),
        depth_scale=1.0,
        depth_trunc=DEPTH_TRUNC_M,
        convert_rgb_to_intensity=False,
    )


def _intrinsic(
    matrix: NDArray[np.float64], width: int, height: int
) -> o3d.camera.PinholeCameraIntrinsic:
    return o3d.camera.PinholeCameraIntrinsic(
        width,
        height,
        float(matrix[0, 0]),
        float(matrix[1, 1]),
        float(matrix[0, 2]),
        float(matrix[1, 2]),
    )
