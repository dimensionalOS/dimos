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


"""Inventory one open tote and upright pump bottles on a surveyed worktop.

The known stock has a square loose bottle and narrower necks above
the tote rim. A neck confined to the image is not sufficient. Check the
pump in metric 3-D and fit the loose bottle's *body* for the grasp.
"""

from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.localize.rim import Cloud, RimTracker
from dimos.perception.localize.support_plane import refine_level_support

XY = tuple[float, float]
MAX_BOTTLE_WIDTH_M = 0.076
RGBD_SYNC_TOLERANCE_S = 0.001


@dataclass(frozen=True)
class PumpInventory:
    container: Transform
    surface_z: float
    packed: tuple[XY, ...]
    loose: tuple[XY, ...]


def pump_tops(points: Cloud, bench: WorkSurface) -> tuple[XY, ...]:
    """Segment distinct pump heads on a metric grid. Counts are never prescribed."""
    x, y, z = points.transpose(2, 0, 1)
    mask = (
        (x > bench.x[0])
        & (x < bench.x[1])
        & (y > bench.y[0])
        & (y < bench.y[1])
        & (z > bench.height + 0.150)
        & (z < bench.height + 0.192)
    )
    visible = points[mask]
    if not len(visible):
        return ()
    # Separation in the work plane survives overlapping silhouettes in the image.
    cell_m = 0.0025
    bins = np.floor((visible[:, :2] - visible[:, :2].min(axis=0)) / cell_m).astype(int)
    extent = bins.max(axis=0) + 1
    if extent.max() > 1600:
        raise ValueError("Pump inventory requires a single worktop")

    def components(indices: NDArray[np.int64]) -> list[NDArray[np.int64]]:
        cells = np.zeros(tuple(extent), dtype=np.uint8)
        cells[tuple(indices.T)] = 1
        count, labels = cv2.connectedComponents(cv2.dilate(cells, np.ones((3, 3), dtype=np.uint8)))
        groups = labels[tuple(indices.T)]
        return [np.flatnonzero(groups == group) for group in range(1, count)]

    # Two pump levers can touch even when the stems below them are
    # completely separate. Partition a shared crown about observed necks,
    # then test the dimensions of each crown independently.
    clusters: list[Cloud] = []
    for group in components(bins):
        if len(group) < 20:
            continue
        points_in_group = visible[group]
        lower = group[points_in_group[:, 2] < bench.height + 0.162]
        stems = [
            visible[lower[index], :2].mean(axis=0)
            for index in components(bins[lower])
            if len(index) >= 20
        ]
        if len(stems) > 1:
            xy = points_in_group[:, None, :2]
            nearest = np.linalg.norm(xy - np.array(stems), axis=2).argmin(axis=1)
            clusters.extend(points_in_group[nearest == i] for i in range(len(stems)))
        else:
            clusters.append(points_in_group)
    result: list[XY] = []
    for cluster in clusters:
        if len(cluster) < 20:
            continue
        top = float(np.percentile(cluster[:, 2], 97))
        crown = cluster[cluster[:, 2] > top - 0.005]
        if not 0.158 < top - bench.height < 0.189 or len(crown) < 12:
            continue
        center, sides, _ = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
        if 0.026 < max(sides) < 0.055 and 0.011 < min(sides) < 0.030:
            result.append((float(center[0]), float(center[1])))
    return tuple(result)


def _loose_body(
    points: Cloud, top: XY, bench: WorkSurface, rim: NDArray[np.float64], size: NDArray[np.float64]
) -> XY:
    near = np.linalg.norm(points[:, :, :2] - np.array(top, dtype=np.float32), axis=-1)
    # The pump paddle is asymmetric. It only seeds a search, it is not
    # the body centre. Find the horizontal shoulder below the collar rather
    # than cropping a fixed circle sized for the old 50 mm stock.
    z = points[:, :, 2] - bench.height
    shoulder = (near < 0.065) & (z > 0.074) & (z < 0.135)
    pixels = points[shoulder]
    # The loose shoulder and lip can appear connected in a depth image.
    # Exclude the measured outer rim in its own frame before fitting the body.
    local = (pixels[:, :2] - rim[:2, 3]) @ rim[:2, :2]
    pixels = pixels[np.any(abs(local) > size[:2] * 0.5 + 0.005, axis=1)]
    if len(pixels) < 50:
        raise ValueError("Loose bottle shoulder is occluded")
    heights = pixels[:, 2] - bench.height
    counts, edges = np.histogram(heights, bins=np.arange(0.074, 0.138, 0.003))
    level = edges[counts.argmax()] + 0.0015
    crown = pixels[np.abs(heights - level) < 0.006]
    center, sides, degrees = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
    if (
        min(sides) < 0.042
        or max(sides) > MAX_BOTTLE_WIDTH_M
        or max(sides) - min(sides) > 0.009
        or abs((degrees + 45) % 90 - 45) > 9
        or np.linalg.norm(np.subtract(center, top)) > 0.017
    ):
        raise ValueError("Loose bottle needs a visible, aligned square body")
    return (float(center[0]), float(center[1]))


def filter_depth(depth: Image) -> Image:
    """Suppress isolated depth noise without filling holes or smoothing across a step.

    Range weights are in metres, independent of the driver's native units.
    Keep the raw frame unmodified for recording and independent replay.
    """
    if depth.format not in (ImageFormat.DEPTH16, ImageFormat.DEPTH) or depth.data.ndim != 2:
        raise ValueError("Expected a calibrated single-channel depth frame")
    z = depth.data.astype(np.float32)
    if depth.format == ImageFormat.DEPTH16:
        z *= 0.001
    valid = np.isfinite(z) & (z > 0)
    z[~valid] = 0
    filtered = cv2.bilateralFilter(z, 5, 0.008, 2)
    filtered[~valid] = 0
    return Image(data=filtered, format=ImageFormat.DEPTH, frame_id=depth.frame_id, ts=depth.ts)


def inventory(
    tracker: RimTracker, bench: WorkSurface, depth: Image, camera: Transform
) -> PumpInventory:
    """Observe the rim, support and bottles at the same acquisition time."""
    container, datum = tracker.observe(depth, camera)
    if datum is None or abs(datum - bench.height) > 0.009:
        raise ValueError("No matching worktop under the tote")
    box = container.to_matrix()
    if not bench.contains(tuple(container.translation)) or abs(box[2, 3] - datum) > 0.006:
        raise ValueError("Tote base does not match the observed support")
    extrinsic = camera.to_matrix().astype(np.float32)
    points = tracker.backproject(depth) @ extrinsic[:3, :3].T + extrinsic[:3, 3]
    packed: list[XY] = []
    loose: list[XY] = []
    for top in pump_tops(points, bench):
        delta = np.subtract(top, box[:2, 3]) @ box[:2, :2]
        margin = tracker.size[:2] * 0.5 - np.abs(delta)
        if min(margin) > 0.008:
            packed.append(top)
        elif min(margin) < -0.035:
            loose.append(_loose_body(points, top, bench, box, tracker.size))
        else:
            raise ValueError("Pump too close to the rim to assign reliably")
    return PumpInventory(container, datum, tuple(packed), tuple(loose))


@dataclass(frozen=True)
class RimClearance:
    """Position of the grasped rim and the base below it, measured above a worktop."""

    ts: float
    center: XY
    gap_m: float
    spread_m: float
    rim_to_base_m: XY = (0.0, 0.0)

    @property
    def base_center(self) -> XY:
        return self.center[0] + self.rim_to_base_m[0], self.center[1] + self.rim_to_base_m[1]


def blue_rim_clearance(
    tracker: RimTracker, bench: WorkSurface, rgb: Image, depth: Image, camera: Transform
) -> RimClearance:
    """Measure a blue tote held over the bench when hands occlude both short edges.

    The standing tote tracker needs a complete level rim on a support. During
    lift or descent identify the long edges by color, check metric extents
    and measure the exposed worktop separately. This does not count contents.
    """
    if (
        not np.isfinite([rgb.ts, depth.ts, camera.ts]).all()
        or max(abs(rgb.ts - depth.ts), abs(depth.ts - camera.ts)) > RGBD_SYNC_TOLERANCE_S
        or not rgb.frame_id
        or not rgb.frame_id == depth.frame_id == camera.child_frame_id
        or rgb.format != ImageFormat.RGB
        or rgb.data.shape != (*depth.data.shape, 3)
        or rgb.data.dtype != np.uint8
    ):
        raise ValueError("Expected synchronized registered RGB, depth and camera pose")
    matrix = camera.to_matrix().astype(np.float32)
    optical = tracker.backproject(depth)
    points = optical @ matrix[:3, :3].T + matrix[:3, 3]
    x, y, z = points.transpose(2, 0, 1)
    red, green, blue = (
        rgb.data[:: tracker.stride, :: tracker.stride].astype(np.int16).transpose(2, 0, 1)
    )
    span_y = (y > bench.y[0]) & (y < bench.y[1])
    above_bench = (
        (z > bench.height + 0.025)
        & (z < bench.height + 0.34)
        & (x > bench.x[0] - 0.20)
        & (x < bench.x[1] + 0.20)
        & span_y
    )
    region = above_bench & (blue - red > 29) & (blue - green > 13) & (green - red > 7)
    # Omit mixed-depth edge pixels, especially along a moving gripper.
    visible = cv2.erode(region.astype(np.uint8), np.ones((3, 3), dtype=np.uint8)) > 0
    sample = points[visible]
    if len(sample) < 120:
        raise ValueError("Insufficient visible blue rim")
    rectangle = cv2.minAreaRect(np.ascontiguousarray(sample[:, :2]))
    center, sides, _ = rectangle
    if np.max(np.abs(sorted(sides, reverse=True) - tracker.size[:2])) > 0.025:
        raise ValueError("Visible rim dimensions disagree with the reviewed tote")
    inside = span_y & (x > bench.x[0]) & (x < bench.x[1])
    outside = (abs(x - center[0]) > tracker.size[1] / 2 + 0.036) | (
        abs(y - center[1]) > tracker.size[0] / 2 + 0.04
    )
    support = refine_level_support(points[inside & outside].astype(float), bench.height)
    high, peak = np.percentile(sample[:, 2], [95, 99])
    # The reviewed blue tote has an 18 mm wide lip. Include its boundary pixels.
    base = tracker.raised_base(points, optical[..., 2], rectangle, above_bench, rim_band_m=0.020)
    gap = base[2] + support.coefficients[3]
    return RimClearance(
        depth.ts,
        (float(center[0]), float(center[1])),
        float(gap),
        float(peak - high),
        (float(base[0] - center[0]), float(base[1] - center[1])),
    )
