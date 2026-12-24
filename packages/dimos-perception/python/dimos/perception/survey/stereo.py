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

"""Calibrated stereo on an existing pair of metric camera poses, without a model download."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.landmarks import CameraView, Point, Reconstruction
from dimos.perception.survey.video import Clip, _frame_pixels

if TYPE_CHECKING:
    import cv2
else:
    import lazy_loader

    cv2 = lazy_loader.load("cv2")


def stereo_partner(
    view: CameraView, candidates: dict[str, CameraView], *, baseline: float = 0.22
) -> str | None:
    """Prefer a lateral baseline and similar viewing directions in a room-scale walk."""
    r = np.asarray(view.camera_from_world)
    scores = {}
    for name, other in candidates.items():
        x, y, z = r @ (np.array(other.center) - view.center)
        lateral = np.hypot(x, y)
        alignment = r[2] @ other.camera_from_world[2]
        if 0.04 <= lateral * (0.22 / baseline) <= 0.75 and abs(z) < lateral and alignment > 0.90:
            scores[name] = abs(np.log(lateral / baseline)) + abs(z) / lateral + 5 * (1 - alignment)
    return min(scores, key=scores.__getitem__) if scores else None


def _disparity(image: NDArray[np.uint8], other: NDArray[np.uint8]) -> NDArray[np.float32]:
    # Running the same matcher in both directions filters occlusions. Keep the
    # search finite on native rasters. Large disparities will have no evidence.
    count = min(320, image.shape[1] // 48 * 16)
    if count < 16:
        raise ValueError("Stereo requires at least 48 columns after rectification")
    matcher = cv2.StereoSGBM.create(
        minDisparity=0,
        numDisparities=count,
        blockSize=5,
        P1=8 * 25,
        P2=32 * 25,
        uniquenessRatio=12,
        speckleWindowSize=80,
        speckleRange=2,
        disp12MaxDiff=1,
        mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    )
    return np.asarray(matcher.compute(image, other), dtype=np.float32) / 16.0


def stereo_depth(
    view: CameraView,
    other: CameraView,
    image: NDArray[np.uint8],
    partner: NDArray[np.uint8],
) -> NDArray[np.float32]:
    """Two original BGR photos to axial metres on the FIRST undistorted raster.

    Poses must already share a metric frame. Return zero for unsupported rays.
    These are estimates from the images, including any errors in their poses.
    """
    w, h = view.width, view.height
    if (other.width, other.height, other.intrinsics) != (w, h, view.intrinsics) or any(
        im.shape != (h, w, 3) or im.dtype != np.uint8 for im in (image, partner)
    ):
        raise ValueError("Stereo requires two original images from the same calibrated lens")
    f, cx, cy, k = view.intrinsics
    lens = np.array([[f, 0, cx - 0.5], [0, f, cy - 0.5], [0, 0, 1.0]])
    dist = np.array([k, 0.0, 0.0, 0.0])
    r = np.asarray(other.camera_from_world)
    translation = r @ (np.asarray(view.center) - other.center)
    if np.linalg.norm(translation) < 1e-6:
        raise ValueError("Stereo needs a nonzero camera baseline")
    left, right, p, q, _, _, _ = cv2.stereoRectify(
        lens,
        dist,
        lens,
        dist,
        (w, h),
        r @ np.asarray(view.camera_from_world).T,
        translation,
        flags=cv2.CALIB_ZERO_DISPARITY,
    )
    axis = int(abs(q[1, 3]) > abs(q[0, 3]))
    flip = q[axis, 3] > 0
    images = []
    masks = []
    for im, rotation in ((image, left), (partner, right)):
        x, y = cv2.initUndistortRectifyMap(lens, dist, rotation, p[:, :3], (w, h), cv2.CV_32FC1)
        gray = cv2.remap(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), x, y, cv2.INTER_LINEAR)
        valid = (x >= 1) & (y >= 1) & (x < w - 2) & (y < h - 2)
        if axis:
            gray, valid = gray.T, valid.T
        if flip:
            gray, valid = gray[:, ::-1], valid[:, ::-1]
        images.append(np.ascontiguousarray(gray, dtype=np.uint8))
        masks.append(valid)
    a, b = images
    d = _disparity(a, b)
    reverse = _disparity(b[:, ::-1].copy(), a[:, ::-1].copy())[:, ::-1]
    row, col = np.indices(a.shape)
    match = np.clip(np.rint(col - d).astype(np.int32), 0, a.shape[1] - 1)
    valid = (
        masks[0]
        & masks[1][row, match]
        & (d > 1)
        & (col >= d)
        & (np.abs(d - reverse[row, match]) <= 1)
    )
    # A smooth unsupported plane in a textureless patch is particularly
    # misleading when reviewing floors and walls.
    contrast = cv2.morphologyEx(a, cv2.MORPH_GRADIENT, np.ones((7, 7), np.uint8))
    valid &= contrast >= 10
    z = np.zeros_like(d)
    np.divide(abs(q[axis, 3]), d, out=z, where=valid)
    if flip:
        z = z[:, ::-1]
    if axis:
        z = z.T
    # Map original pinhole rays to the rectified camera, then undo the
    # change of optical axis. Rectified Z is not generally source Z.
    u, v = cv2.initUndistortRectifyMap(p[:, :3], None, left.T, lens, (w, h), cv2.CV_32FC1)
    depth = cv2.remap(z, u, v, cv2.INTER_NEAREST)
    scale = (
        left[2, 0] * (np.arange(w) - lens[0, 2])[None, :]
        + left[2, 1] * (np.arange(h) - lens[1, 2])[:, None]
    ) / f + left[2, 2]
    result = np.zeros((h, w), dtype=np.float32)
    np.divide(depth, scale, out=result, where=scale > 1e-6)
    return result


def stereo_samples(
    capture: Path, model: Reconstruction, tracks: Point
) -> tuple[Point, dict[str, str]]:
    """Sample extra matches across the walk for plane fitting in the unscaled frame.

    Pick a baseline from the observed scene distance and the disparity search
    range. Projection and matching use the original camera rasters. The result
    constrains alignment only and never becomes a visual or collision mesh.
    """
    frames = {
        f.image: f for f in Clip.model_validate_json((capture / "clip.json").read_bytes()).frames
    }
    names = sorted(model.views)
    rng = np.random.default_rng(218)
    pairs: dict[str, str] = {}
    samples = [tracks]
    for i in np.linspace(0, len(names) - 1, min(8, len(names)), dtype=int):
        key = names[i]
        view = model.views[key]
        f, x, y, _ = view.intrinsics
        distance = np.median(np.linalg.norm(tracks - view.center, axis=1))
        baseline = float(min(view.width / 9, 100) * distance / f)
        partner = stereo_partner(view, model.views, baseline=baseline)
        if partner is None:
            continue
        other = model.views[partner]
        depth = stereo_depth(
            view,
            other,
            _frame_pixels(capture, frames[key], view),
            _frame_pixels(capture, frames[partner], other),
        )
        pairs[key] = partner
        v, u = np.nonzero(depth)
        take = rng.choice(len(u), size=min(16000, len(u)), replace=False)
        v, u = v[take], u[take]
        rays = np.column_stack(((u + 0.5 - x) / f, (v + 0.5 - y) / f, np.ones(len(v))))
        samples.append(
            np.asarray(
                (rays * depth[v, u, None]) @ view.camera_from_world + view.center, dtype=float
            )
        )
    return np.vstack(samples), pairs
