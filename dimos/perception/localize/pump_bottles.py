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


"""Inventory an open tote, its contents and loose pumps on a surveyed worktop.

The known stock has square and cylindrical bottles with narrow necks above
the tote rim. A neck confined to the image is not sufficient. Check the
pump in metric 3-D and fit the loose bottle's *body* for the grasp.
"""

from collections.abc import Iterator
from dataclasses import dataclass, field

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.localize.rim import Cloud, RimTracker
from dimos.perception.localize.scene_centers import SceneCenters
from dimos.perception.localize.support_plane import refine_level_support

XY = tuple[float, float]
MIN_BOTTLE_WIDTH_M = 0.042
MAX_BOTTLE_WIDTH_M = 0.076
_PUMP_HEIGHT_M = 0.192
# The same metric neighbourhood used to separate adjacent depth surfaces.
_CELL_M = 0.0025
_PITCH_M = 2 * _CELL_M
_MIN_AREA_M2 = np.pi * (MIN_BOTTLE_WIDTH_M / 2) ** 2
RGBD_SYNC_TOLERANCE_S = 0.001


@dataclass(frozen=True)
class SideGrasp:
    """Axial direction and barrel center height of a bottle lying on the worktop."""

    yaw: float
    height_m: float


@dataclass(frozen=True)
class PumpInventory:
    container: Transform
    surface_z: float
    packed: tuple[XY, ...]
    loose: tuple[XY, ...]
    loose_widths: tuple[float, ...] = ()  # full body widths in metres, in loose order
    loose_yaws: tuple[float, ...] = ()  # nearest square face, radians. Round bodies use zero
    loose_pumps: tuple[XY | None, ...] = ()  # visible crown centers, None for cropped necks

    # Observed height above the support inside the measured tote floor.
    # A pump hidden by a neighbour is still distinct from an empty pocket.
    contents: Cloud | None = field(default=None, repr=False, compare=False)

    learned: bool = False
    completion_logit: float | None = None
    side_grasps: tuple[SideGrasp | None, ...] = ()

    @property
    def load_complete(self) -> bool:
        """Learned scene decision or the observed loose status of a centers-only model."""
        if self.completion_logit is not None:
            return self.completion_logit > 0
        return bool(self.packed) and not self.loose

    def added_body(self, previous: "PumpInventory") -> bool:
        """A bottle-sized new surface inside the rim, allowing one cell of registration shift."""
        if self.contents is None or previous.contents is None:
            return False
        prior = cv2.dilate(previous.contents, np.ones((3, 3), dtype=np.uint8))
        new = self.contents - prior >= MIN_BOTTLE_WIDTH_M
        return bool(np.count_nonzero(new) * _PITCH_M**2 >= _MIN_AREA_M2)

    def occupied(self, pockets: tuple[XY, ...]) -> tuple[XY, ...]:
        """Measure body footprints in disjoint pockets given in the tote's long/short axes."""
        if self.contents is None:
            return ()
        xy = (np.argwhere(self.contents > 0) + 0.5 - np.array(self.contents.shape) / 2) * _PITCH_M
        result = []
        box = self.container.to_matrix()
        axes = _floor_axes(box)
        for pocket in pockets:
            within = np.linalg.norm(xy - pocket, axis=1) < MAX_BOTTLE_WIDTH_M / 2
            if np.count_nonzero(within) * _PITCH_M**2 >= _MIN_AREA_M2:
                x, y = box[:2, 3] + axes @ xy[within].mean(axis=0)
                result.append((float(x), float(y)))
        return tuple(result)


def _floor_axes(box: NDArray[np.float64]) -> NDArray[np.float64]:
    # The long axis is defined modulo pi. Keep its sign across views from
    # opposite ends of the bench so two depth maps use the same cells.
    axes = box[:2, :2]
    return axes if axes[np.argmax(abs(axes[:, 0])), 0] > 0 else -axes


def _contents(points: Cloud, box: NDArray[np.float64], floor_m: XY, rim_height: float) -> Cloud:
    """Rasterize only measured surfaces. Leave unseen cells empty."""
    half = np.array(floor_m) / 2
    extent = np.ceil(half / _PITCH_M).astype(int)
    height = np.zeros(tuple(2 * extent), dtype=np.float32)
    # Include a bottle lying on its side or standing on the lip, not the
    # room behind it. Use the same height extent as the loose pump detector.
    z = points[:, :, 2] - box[2, 3]
    visible = points[(z > MIN_BOTTLE_WIDTH_M) & (z < rim_height + _PUMP_HEIGHT_M)]
    local = (visible[:, :2] - box[:2, 3]) @ _floor_axes(box)
    inside = (np.abs(local) < half).all(axis=1)
    bins = np.floor(local[inside] / _PITCH_M).astype(int) + extent
    np.maximum.at(height, tuple(bins.T), visible[inside, 2] - box[2, 3])
    return height


def pump_tops(points: Cloud, bench: WorkSurface) -> tuple[XY, ...]:
    """Segment distinct pump heads on a metric grid. Counts are never prescribed."""
    x, y, z = points.transpose(2, 0, 1)
    mask = (
        (x > bench.x[0])
        & (x < bench.x[1])
        & (y > bench.y[0])
        & (y < bench.y[1])
        & (z > bench.height + 0.150)
        & (z < bench.height + _PUMP_HEIGHT_M)
    )
    visible = points[mask]
    if not len(visible):
        return ()
    # Separation in the work plane survives overlapping silhouettes in the image.
    cell_m = _CELL_M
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

    def surfaces(group: NDArray[np.int64]) -> Iterator[tuple[NDArray[np.int64], bool]]:
        # A leaning bottle can project across a neighbour's paddle. Separate
        # surfaces in XYZ before a wall crossing the top of the search slab
        # can become a false crown or obscure the real one underneath.
        cloud = visible[group]
        above = cloud[:, 2] >= bench.height + 0.189
        if not above.any():
            yield group, False
            return
        pairs = cKDTree(cloud).query_pairs(2 * cell_m, output_type="ndarray")
        graph = coo_matrix((np.ones(len(pairs)), pairs.T), shape=(len(group), len(group)))
        count, labels = connected_components(graph, directed=False)
        for i in range(count):
            if not np.any(labels[above] == i):
                yield group[labels == i], True

    # Two pump levers can touch even when the stems below them are
    # completely separate. Partition a shared crown about observed necks,
    # then test the dimensions of each crown independently.
    stem_z = bench.height + 0.162
    clusters: list[tuple[NDArray[np.int64], bool]] = []
    for group, shared in (part for blob in components(bins) for part in surfaces(blob)):
        if len(group) < 20:
            continue
        points_in_group = visible[group]
        lower = group[points_in_group[:, 2] < stem_z]
        stems = [
            visible[lower[index], :2].mean(axis=0)
            for index in components(bins[lower])
            if len(index) >= 20
        ]
        if len(stems) > 1:
            xy = points_in_group[:, None, :2]
            nearest = np.linalg.norm(xy - np.array(stems), axis=2).argmin(axis=1)
            clusters.extend((group[nearest == i], True) for i in range(len(stems)))
        else:
            clusters.append((group, shared))
    result: list[XY] = []
    top_row = mask[0].sum()
    for indices, shared in clusters:
        if len(indices) < 20:
            continue
        cluster = visible[indices]
        top = float(np.percentile(cluster[:, 2], 97))
        if not 0.158 < top - bench.height < 0.189:
            continue
        cap_z = top - 0.005
        crown = cluster[cluster[:, 2] > cap_z]
        if len(crown) < 12 and not shared:
            continue
        center, sides, _ = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
        # A tilted paddle or the tip of a touching neighbour can leave a
        # short top slice. Measure the full paddle above the stem.
        if cap_z > stem_z and (len(crown) < 12 or max(sides) <= 0.026):
            crown = cluster[cluster[:, 2] > stem_z]
            center, sides, _ = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
        elif cap_z <= stem_z and (
            max(sides) <= 0.026 or (top < stem_z and np.any(indices < top_row))
        ):
            # A clipped collar ends at the image edge. A low, inclined one
            # must reach the shoulder band in the same neighbourhood. Both
            # require a bottle-width shoulder and a full collar footprint.
            if np.any(indices < top_row):
                crown = cluster
            else:
                neck = points[(z > bench.height + 0.135) & (z < stem_z)]
                distance = np.linalg.norm(neck[:, :2] - cluster[:, :2].mean(axis=0), axis=1)
                crown = neck[distance < 0.030]
                if not len(crown) or crown[:, 2].min() > bench.height + 0.140:
                    continue
            center, sides, _ = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
            shoulder = points[(z > bench.height + 0.120) & (z < bench.height + 0.140), :2]
            radius = np.linalg.norm(shoulder - center, axis=1)
            shoulder = shoulder[radius <= MAX_BOTTLE_WIDTH_M / 2]
            if not len(shoulder) or max(cv2.minAreaRect(shoulder)[1]) < 0.042:
                continue
        if len(crown) >= 12 and 0.026 < max(sides) < 0.055 and 0.011 < min(sides) < 0.030:
            result.append((float(center[0]), float(center[1])))
    return tuple(result)


def _cropped_necks(points: Cloud, bench: WorkSurface) -> list[XY]:
    """Locate a narrow neck crossing any edge of the head camera image."""
    x, y, z = points.transpose(2, 0, 1)
    stems = (
        (x > bench.x[0])
        & (x < bench.x[1])
        & (y > bench.y[0])
        & (y < bench.y[1])
        & (z > bench.height + 0.135)
        & (z < bench.height + 0.158)
    )
    if not (stems[[0, -1], :].any() or stems[:, [0, -1]].any()):
        return []
    _, labels = cv2.connectedComponents(stems.astype(np.uint8))
    result: list[XY] = []
    edges = np.concatenate((labels[0], labels[-1], labels[:, 0], labels[:, -1]))
    for label in np.unique(edges[edges > 0]):
        neck = points[labels == label, :2]
        center, sides, _ = cv2.minAreaRect(np.ascontiguousarray(neck))
        if 0.011 < max(sides) < 0.030:
            result.append((float(center[0]), float(center[1])))
    return result


def _loose_bodies(
    points: Cloud,
    tops: list[XY],
    bench: WorkSurface,
    rim: NDArray[np.float64],
    size: NDArray[np.float64],
) -> list[tuple[XY, float, float]]:
    """Partition the visible bodies by pump axis before fitting adjacent bottles."""
    if not tops:
        return []
    z = points[:, :, 2] - bench.height
    pixels = points[(z > 0.042) & (z < 0.135)]
    # Exclude the measured outer rim before assigning shoulder and wall points.
    local = (pixels[:, :2] - rim[:2, 3]) @ rim[:2, :2]
    pixels = pixels[np.any(abs(local) > size[:2] * 0.5 + 0.005, axis=1)]
    axes = np.array(tops, dtype=np.float32)
    if len(tops) > 1:
        # The asymmetric paddle can overhang the shoulder. Refine its axis
        # with the visible stem between the shoulder and the lowest crown.
        stems = points[(z > 0.135) & (z < 0.158), :2]
        for i, top in enumerate(axes):
            neck = stems[np.linalg.norm(stems - top, axis=1) < 0.030]
            if len(neck):
                axes[i] = cv2.minAreaRect(np.ascontiguousarray(neck))[0]
    owner = np.argmin(np.sum((pixels[:, None, :2] - axes) ** 2, axis=2), axis=1)
    return [_loose_body(pixels[owner == i], top, bench) for i, top in enumerate(tops)]


def _loose_body(pixels: Cloud, top: XY, bench: WorkSurface) -> tuple[XY, float, float]:
    """Measure a square shoulder or a round barrel below the observed pump."""
    pixels = pixels[np.linalg.norm(pixels[:, :2] - top, axis=1) < 0.065]
    heights = pixels[:, 2] - bench.height
    if np.count_nonzero(heights > 0.074) < 50:
        raise ValueError("Loose bottle shoulder is occluded")

    # The round stock tapers above its barrel. The shoulder alone is both
    # too narrow and foreshortened. Fit the vertical wall below the taper
    # in the common straight-sided band of the stock. For wall points p,
    # 2 p.c + (r² - c.c) = p.p, in horizontal axes about the pump.
    bin_m = 0.003
    wall = pixels[heights < 0.090, :2] - top
    if len(wall) >= 50:
        design = np.column_stack((2 * wall, np.ones(len(wall))))
        fit = np.linalg.lstsq(design, np.sum(wall**2, axis=1), rcond=None)[0]
        offset = fit[:2]
        distances = np.linalg.norm(wall - offset, axis=1)
        radius = float(distances.mean())
        # A nearby bottle can hide part of the barrel. Require the visible
        # arc to bow by one depth bin, twice the allowed radial scatter.
        # For chord c, radius r and sagitta s, c² = 4s(2r - s).
        chord = max(cv2.minAreaRect(wall.astype(np.float32))[1])
        if (
            MIN_BOTTLE_WIDTH_M <= 2 * radius <= MAX_BOTTLE_WIDTH_M
            and np.linalg.norm(offset) <= 0.017
            and chord**2 >= 4 * bin_m * (2 * radius - bin_m)
            and distances.std() <= bin_m / 2
        ):
            return (float(top[0] + offset[0]), float(top[1] + offset[1])), 2 * radius, 0.0

    counts, edges = np.histogram(heights, bins=np.arange(0.074, 0.138, bin_m))
    level = edges[counts.argmax()] + bin_m / 2
    crown = pixels[np.abs(heights - level) < 0.006]
    center, sides, degrees = cv2.minAreaRect(np.ascontiguousarray(crown[:, :2]))
    if (
        min(sides) < MIN_BOTTLE_WIDTH_M
        or max(sides) > MAX_BOTTLE_WIDTH_M
        or max(sides) - min(sides) > 0.009
        or np.linalg.norm(np.subtract(center, top)) > 0.017
    ):
        raise ValueError("Loose bottle needs a visible square body or cylindrical barrel")
    # Include the vertical faces as well as the rounded shoulder when
    # measuring the span between opposed pads along the fitted square axes.
    angle = np.deg2rad(degrees)
    axes = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    width = float(np.ptp(pixels[:, :2] @ axes, axis=0).max())
    return (float(center[0]), float(center[1])), width, float(np.deg2rad((degrees + 45) % 90 - 45))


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
    tracker: RimTracker,
    bench: WorkSurface,
    depth: Image,
    camera: Transform,
    *,
    floor_m: XY | None = None,
    blue_rim_rgb: Image | None = None,
    model: SceneCenters | None = None,
) -> PumpInventory:
    """Observe the rim, support and bottles at the same acquisition time."""
    mask = _blue_rim(tracker, blue_rim_rgb, depth, camera) if blue_rim_rgb is not None else None
    container, datum = tracker.observe(depth, camera, rim_mask=mask)
    if datum is None or abs(datum - bench.height) > 0.009:
        raise ValueError("No matching worktop under the tote")
    box = container.to_matrix()
    if not bench.contains(tuple(container.translation)) or abs(box[2, 3] - datum) > 0.006:
        raise ValueError("Tote base does not match the observed support")
    extrinsic = camera.to_matrix().astype(np.float32)
    points = tracker.backproject(depth) @ extrinsic[:3, :3].T + extrinsic[:3, 3]
    if model is not None:
        assert blue_rim_rgb is not None
        rgb = blue_rim_rgb.data[:: tracker.stride, :: tracker.stride]
        origin = np.array([bench.x[0], bench.y[0], datum], dtype=np.float32)
        extent = (bench.x[1] - bench.x[0], bench.y[1] - bench.y[0])
        objects, score = model.observe(points, rgb, origin, extent)
        free = [o for o in objects if o.label in (1, 3)]
        # The auxiliary outputs encode width in cm relative to 6 cm, the
        # quarter-turn face angle as a unit vector, and the stem-to-paddle
        # midpoint displacement in cm. Neither size nor angle filters detections.
        return PumpInventory(
            container,
            datum,
            tuple(o.xy for o in objects if o.label == 2),
            tuple(o.xy for o in free),
            tuple((6 + o.attributes[0]) * 0.01 for o in free),
            tuple(
                float(np.arctan2(o.attributes[2], o.attributes[1]) / 4) if o.label == 1 else 0.0
                for o in free
            ),
            tuple(
                (o.xy[0] + o.attributes[3] * 0.01, o.xy[1] + o.attributes[4] * 0.01)
                if o.label == 1
                else None
                for o in free
            ),
            learned=True,
            completion_logit=score,
            side_grasps=tuple(
                SideGrasp(
                    float(np.arctan2(o.attributes[2], o.attributes[1]) / 2), o.attributes[5] * 0.01
                )
                if o.label == 3
                else None
                for o in free
            ),
        )
    packed: list[XY] = []
    outside: list[XY] = []
    for top in pump_tops(points, bench):
        delta = np.subtract(top, box[:2, 3]) @ box[:2, :2]
        margin = tracker.size[:2] * 0.5 - np.abs(delta)
        if min(margin) > 0.008:
            packed.append(top)
        elif min(margin) < -0.035:
            outside.append(top)
        else:
            raise ValueError("Pump too close to the rim to assign reliably")
    visible_pumps = len(outside)
    # A paddle can extend out of frame while its neck and body remain visible.
    # A clipped neck only seeds a measured loose-body fit, never a packed count.
    for neck in _cropped_necks(points, bench):
        delta = np.subtract(neck, box[:2, 3]) @ box[:2, :2]
        if min(tracker.size[:2] * 0.5 - np.abs(delta)) < -0.035 and all(
            np.linalg.norm(np.subtract(neck, top)) > 0.030 for top in outside
        ):
            outside.append(neck)
    bodies = _loose_bodies(points, outside, bench, box, tracker.size)
    return PumpInventory(
        container,
        datum,
        tuple(packed),
        tuple(center for center, _, _ in bodies),
        tuple(width for _, width, _ in bodies),
        tuple(yaw for _, _, yaw in bodies),
        tuple(top if i < visible_pumps else None for i, top in enumerate(outside)),
        _contents(points, box, floor_m, tracker.size[2]) if floor_m is not None else None,
    )


@dataclass(frozen=True)
class RimClearance:
    """Position of the grasped rim and the base below it, measured above a worktop."""

    ts: float
    center: XY
    gap_m: float
    spread_m: float
    rim_to_base_m: XY = (0.0, 0.0)
    base_drop_m: float = 0.0  # center to lowest corner of the observed tilted footprint

    @property
    def base_center(self) -> XY:
        return self.center[0] + self.rim_to_base_m[0], self.center[1] + self.rim_to_base_m[1]


def _blue_rim(
    tracker: RimTracker, rgb: Image, depth: Image, camera: Transform
) -> NDArray[np.bool_]:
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
    red, green, blue = (
        rgb.data[:: tracker.stride, :: tracker.stride].astype(np.int16).transpose(2, 0, 1)
    )
    mask: NDArray[np.bool_] = (blue - red > 29) & (blue - green > 13) & (green - red > 7)
    return mask


def blue_rim_clearance(
    tracker: RimTracker,
    bench: WorkSurface,
    rgb: Image,
    depth: Image,
    camera: Transform,
    *,
    base_m: XY | None = None,
) -> RimClearance:
    """Measure a blue tote held over the bench when hands occlude both short edges.

    The standing tote tracker needs a complete level rim on a support. During
    lift or descent identify the long edges by color, check metric extents
    and measure the exposed worktop separately. This does not count contents.
    """
    blue = _blue_rim(tracker, rgb, depth, camera)
    matrix = camera.to_matrix().astype(np.float32)
    optical = tracker.backproject(depth)
    points = optical @ matrix[:3, :3].T + matrix[:3, 3]
    x, y, z = points.transpose(2, 0, 1)
    span_y = (y > bench.y[0]) & (y < bench.y[1])
    above_bench = (
        (z > bench.height + 0.025)
        & (z < bench.height + 0.34)
        & (x > bench.x[0] - 0.20)
        & (x < bench.x[1] + 0.20)
        & span_y
    )
    region = above_bench & blue
    # Omit mixed-depth edge pixels, especially along a moving gripper.
    visible = cv2.erode(region.astype(np.uint8), np.ones((3, 3), dtype=np.uint8)) > 0
    sample = points[visible]
    if len(sample) < 120:
        raise ValueError("Insufficient visible blue rim")
    center, base, drop = tracker.raised_base(
        points, optical[..., 2], region, visible, matrix, base_m=base_m
    )
    inside = span_y & (x > bench.x[0]) & (x < bench.x[1])
    outside = (abs(x - center[0]) > tracker.size[1] / 2 + 0.036) | (
        abs(y - center[1]) > tracker.size[0] / 2 + 0.04
    )
    support = refine_level_support(points[inside & outside].astype(float), bench.height)
    high, peak = np.percentile(sample[:, 2], [95, 99])
    gap = base[2] + support.coefficients[3]
    return RimClearance(
        depth.ts,
        (float(center[0]), float(center[1])),
        float(gap),
        float(peak - high),
        (float(base[0] - center[0]), float(base[1] - center[1])),
        drop,
    )
