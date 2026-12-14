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

"""The RGB-only lift: an object resting on a support plane, from its outlines in several views.

A point can belong to the object only if every camera that can judge it shows it inside the
object's outline. Cameras cannot judge points outside their picture, behind them, or behind
pixels marked *blind* (for example the robot's own arm). The carved space (the visual hull) is
larger than the object: a wedge above it that no camera rules out. So the object's top is the
lowest height whose part of the hull still explains almost all outline pixels in every view,
and the object is the hull below that top.

With a single view the depth along the camera rays is unknown: the object is assumed to rest
on the support, and its height comes from one of three places, in turn (``height_from``):

- ``given``: the caller's (an agent that knows a puck is flat);
- ``depth``: the camera's aligned depth (``rgb.depth_top`` lifts the outline through it);
- ``guess``: about as tall as it is wide, with the footprint where the outline's rays meet the
  support plane (stretched away from the camera).

With a known height the footprint is where the rays meet half that height: a flat object's
place to a few mm, a tall one's to about a centimetre (its near side is seen to the support,
its far side only to the top), against several centimetres guessed.

:func:`seen_view` makes an outline a :class:`HullView` (blind pixels taken out),
:func:`match_views` groups several objects' outlines across cameras, and
:func:`measure_hull` measures one group. ``rgb.detect_views`` and ``rgb.lift_views`` run
these on posed pictures.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray
from scipy.optimize import linear_sum_assignment, minimize

from dimos.perception.camera_view import CameraView, rays_on_plane, triangulate

FloatArray = NDArray[np.float64]
BoolImage = NDArray[np.bool_]


@dataclass(frozen=True)
class HullConfig:
    voxel_m: float = 0.003
    max_voxels: int = 2_000_000
    max_height_m: float = 0.40
    below_support_m: float = 0.008
    margin_m: float = 0.02
    #: Share of each outline's pixels the object below its top must explain.
    top_share: float = 0.985
    #: How far below the whole hull's share the top may stay.
    top_slack: float = 0.004
    #: Outline dilation (pixels) before carving, for edge pixels and small pose errors.
    edge_px: int = 1


@dataclass
class HullView:
    """One picture: the camera, the object's outline, and pixels that cannot judge anything."""

    camera: CameraView
    mask: BoolImage
    blind: BoolImage | None = None


@dataclass
class HullMeasurement:
    """One object measured from its outlines (metres and degrees, in the views' world frame).

    Attributes:
        center: Middle of the measured volume.
        size: Length along ``yaw_deg``, width across it, height.
        points: The carved hull below the top (one view: the outline's footprint on the
            support); larger than the object.
        views_used: The cameras whose outlines it was measured from.
        single_view: Measured from one camera: its place along the camera's rays rests on its
            height (see ``height_from`` and ``warnings``).
        gap_m: How far the views' outline-centre rays pass from one point.
        outline: Corners of the fitted shape (a box's 8, a round shape's two rings).
        height_from: Where the height came from: ``views`` (carved from several),
            ``depth``, ``given`` (by the caller) or ``guess``.
    """

    center: FloatArray
    size: FloatArray  # length (along yaw), width, height
    yaw_deg: float
    top_z: float
    bottom_z: float
    points: FloatArray
    views_used: list[str]
    single_view: bool
    gap_m: float | None
    warnings: list[str] = field(default_factory=list)
    #: "box" or "round" (a frustum): the shape whose silhouettes best match the outlines.
    shape: str = "unknown"
    fit_iou: float | None = None
    #: Round shapes: (bottom, top) diameters.
    diameters: tuple[float, float] | None = None
    outline: FloatArray = field(default_factory=lambda: np.empty((0, 3)))
    height_from: str = "views"


UP = np.array([0.0, 0.0, 1.0])
#: Outline pixels whose rays outline the search region, and the single view's footprint.
REGION_PIXELS = 2000
FOOTPRINT_PIXELS = 4000


def _outline_rays(view: HullView, max_pixels: int) -> tuple[FloatArray, FloatArray]:
    """The rays through up to ``max_pixels`` of the outline's pixels, spread over it."""
    rows, cols = np.nonzero(view.mask)
    pick = np.linspace(0, len(rows) - 1, min(len(rows), max_pixels)).astype(int)
    origin, directions = view.camera.pixel_rays(
        np.column_stack([cols[pick], rows[pick]]).astype(float)
    )
    return origin, np.atleast_2d(directions)


def _on_level(origin: FloatArray, directions: FloatArray, z: float) -> FloatArray:
    """Where the rays meet the level plane at height ``z``; rays that miss it are left out."""
    points = rays_on_plane(origin, directions, [0.0, 0.0, z], UP)
    return points[np.isfinite(points).all(axis=1)]


def _extent(points: FloatArray) -> tuple[FloatArray, FloatArray, float]:
    """Centre, size (length, width) and yaw of points' xy footprint (principal axes)."""
    xy = points[:, :2]
    mean = xy.mean(axis=0)
    if len(xy) < 3:
        return mean, np.zeros(2), 0.0
    _, _, vt = np.linalg.svd(xy - mean, full_matrices=False)
    axis = vt[0]
    if axis[0] < 0:
        axis = -axis
    yaw = float(np.degrees(np.arctan2(axis[1], axis[0])))
    across = np.array([-axis[1], axis[0]])
    along_values = (xy - mean) @ axis
    across_values = (xy - mean) @ across
    lo_a, hi_a = np.percentile(along_values, [1, 99])
    lo_c, hi_c = np.percentile(across_values, [1, 99])
    centre = mean + axis * (lo_a + hi_a) / 2 + across * (lo_c + hi_c) / 2
    return centre, np.array([hi_a - lo_a, hi_c - lo_c]), yaw


def _shape_points(shape: str, params: FloatArray, bottom: float) -> FloatArray:
    """Corner points of a box ``(cx, cy, length, width, yaw_rad, top)`` or a round shape (a
    frustum: cylinder, bowl, cup) ``(cx, cy, bottom_radius, top_radius, top)`` standing on
    ``bottom``."""
    if shape == "box":
        cx, cy, length, width, yaw, top = params
        local = np.array([[sx * length / 2, sy * width / 2] for sx in (-1, 1) for sy in (-1, 1)])
        c, s = np.cos(yaw), np.sin(yaw)
        xy = local @ np.array([[c, s], [-s, c]]) + [cx, cy]
    else:
        cx, cy, bottom_radius, top_radius, top = params
        angle = np.linspace(0, 2 * np.pi, 32, endpoint=False)
        ring = np.column_stack([np.cos(angle), np.sin(angle)])
        return np.vstack(
            [
                np.column_stack([cx + r * ring[:, 0], cy + r * ring[:, 1], np.full(32, z)])
                for r, z in ((bottom_radius, bottom), (top_radius, top))
            ]
        )
    return np.vstack([np.column_stack([xy, np.full(len(xy), z)]) for z in (bottom, top)])


class _SilhouetteFit:
    """Mean intersection-over-union of a shape's projected outline with each view's outline."""

    def __init__(self, views: Sequence[HullView], bottom: float) -> None:
        self.bottom = bottom
        self.rois = []
        for view in views:
            rows, cols = np.nonzero(view.mask)
            pad = int(max(40, 0.5 * max(np.ptp(rows), np.ptp(cols))))
            r0, r1 = max(rows.min() - pad, 0), min(rows.max() + pad + 1, view.mask.shape[0])
            c0, c1 = max(cols.min() - pad, 0), min(cols.max() + pad + 1, view.mask.shape[1])
            mask = view.mask[r0:r1, c0:c1]
            judged = np.ones_like(mask) if view.blind is None else ~view.blind[r0:r1, c0:c1]
            self.rois.append((view.camera, np.array([c0, r0]), mask & judged, judged))

    def iou(self, shape: str, params: FloatArray) -> float:
        import cv2

        sizes = params[2:4]
        if np.any(sizes <= 0.002):
            return 0.0
        if params[-1] <= self.bottom + 0.002:
            return 0.0
        points = _shape_points(shape, params, self.bottom)
        total = 0.0
        for camera, offset, mask, judged in self.rois:
            uv, depth = camera.project(points)
            if np.any(depth <= 0):
                return 0.0
            outline = cv2.convexHull(np.round((uv - offset) * 4).astype(np.int32))
            drawn = np.zeros(mask.shape, np.uint8)
            cv2.fillConvexPoly(drawn, outline, 1, lineType=cv2.LINE_8, shift=2)
            drawn_b = drawn.astype(bool) & judged
            union = int((drawn_b | mask).sum())
            total += int((drawn_b & mask).sum()) / union if union else 0.0
        return total / len(self.rois)

    def fit(self, shape: str, start: FloatArray, steps: FloatArray) -> tuple[FloatArray, float]:
        """Fit every parameter but the last (the top height), which stays as the hull found it.

        Views from almost straight above cannot tell a short object from a tall narrow one; the
        hull's top (the lowest that explains the outlines) settles that.
        """
        start = np.asarray(start, dtype=float)
        top = start[-1]
        steps = np.asarray(steps, dtype=float)[:-1]

        def full(x: FloatArray) -> FloatArray:
            return np.append(x, top)

        best = start[:-1]
        for _ in range(2):  # restart once from the best point with a fresh simplex
            simplex = np.vstack([best, best + np.diag(steps)])
            result = minimize(
                lambda x: 1.0 - self.iou(shape, full(x)),
                best,
                method="Nelder-Mead",
                options={"initial_simplex": simplex, "maxfev": 600, "xatol": 2e-4, "fatol": 1e-4},
            )
            best = result.x
        return full(best), self.iou(shape, full(best))


#: Views closer than this to vertical (degrees) see an object's outline but barely its height.
STEEP_VIEW_DEG = 35.0


def _voxel_radius_px(view: HullView, seen: FloatArray, voxel: float) -> int:
    """Half a voxel's width in ``view``'s pixels at the median depth of the points it sees
    (``seen``): points behind the camera, or none at all, must not shrink that depth to nothing
    and blow the radius up (a camera looking level sees most of the region behind it)."""
    if len(seen) == 0:
        return 1
    depth = float(np.median(view.camera.project(seen)[1]))
    return max(1, int(np.ceil(voxel * view.camera.K[0, 0] / max(depth, voxel) / 2)))


def _slant_deg(camera: CameraView, point: FloatArray) -> float:
    """Angle (degrees) between vertical and the camera's line of sight to ``point``."""
    ray = np.asarray(point, dtype=float) - camera.position
    return float(np.degrees(np.arccos(abs(ray[2]) / np.linalg.norm(ray))))


def measure_hull(
    views: Sequence[HullView],
    support_z: float,
    config: HullConfig | None = None,
    height: float | None = None,
    height_from: str = "given",
) -> HullMeasurement:
    """Measure one object from outlines in one or more views.

    ``height``: the object's height above the support, when known (``height_from`` says how:
    ``given`` or ``depth``); it settles a single view's measurement (several views carve their
    own).
    """
    import cv2

    cfg = config or HullConfig()
    views = [view for view in views if view.mask.any()]
    if not views:
        raise ValueError("no view shows the object")
    kernel = np.ones((2 * cfg.edge_px + 1, 2 * cfg.edge_px + 1), np.uint8)
    masks = [cv2.dilate(view.mask.astype(np.uint8), kernel).astype(bool) for view in views]

    if len(views) == 1:
        return _single_view(views[0], support_z, height, height_from)

    # Search region: where the outlines' rays cross the support and the highest plane.
    corners = []
    for view in views:
        rays = _outline_rays(view, REGION_PIXELS)
        corners += [_on_level(*rays, z) for z in (support_z, support_z + cfg.max_height_m)]
    region = np.vstack(corners)
    low = np.array([*region[:, :2].min(axis=0) - cfg.margin_m, support_z - cfg.below_support_m])
    high = np.array([*region[:, :2].max(axis=0) + cfg.margin_m, support_z + cfg.max_height_m])
    voxel = cfg.voxel_m
    volume = float(np.prod(high - low))
    if volume / voxel**3 > cfg.max_voxels:
        voxel = (volume / cfg.max_voxels) ** (1 / 3)
    axes = [np.arange(lo + voxel / 2, hi, voxel) for lo, hi in zip(low, high, strict=True)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)

    inside_votes = np.zeros(len(grid), dtype=np.int32)
    keep = np.ones(len(grid), dtype=bool)
    projections = []
    for view, mask in zip(views, masks, strict=True):
        uv, depth = view.camera.project(grid)
        u = np.round(uv[:, 0]).astype(np.int64)
        v = np.round(uv[:, 1]).astype(np.int64)
        height, width = mask.shape
        visible = (depth > 0) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
        judged = visible.copy()
        if view.blind is not None:
            judged[visible] &= ~view.blind[v[visible], u[visible]]
        hit = np.zeros(len(grid), dtype=bool)
        hit[judged] = mask[v[judged], u[judged]]
        keep &= ~(judged & ~hit)
        inside_votes += hit
        projections.append((u, v, judged))
    keep &= inside_votes > 0
    if not keep.any():
        raise ValueError("the views do not agree on any point (outlines of different objects?)")

    kept = np.nonzero(keep)[0]
    order = kept[np.argsort(grid[kept, 2])]
    # Lowest top that explains the outlines: grow the object upward level by level.
    levels = np.unique(np.round(grid[order, 2] / voxel).astype(np.int64))
    covered = [np.zeros_like(mask) for mask in masks]
    totals = [max(int(view.mask.sum()), 1) for view in views]
    radius = [
        _voxel_radius_px(view, grid[kept[judged[kept]]], voxel)
        for view, (_u, _v, judged) in zip(views, projections, strict=True)
    ]
    level_of = np.round(grid[order, 2] / voxel).astype(np.int64)
    # Share of each outline explained by the hull up to each level, growing upward.
    shares = np.zeros((len(levels), len(views)))
    cursor = 0
    for row, level in enumerate(levels):
        end = cursor + int(np.searchsorted(level_of[cursor:], level, side="right"))
        batch = order[cursor:end]
        cursor = end
        for index, (view, (u, v, judged)) in enumerate(zip(views, projections, strict=True)):
            sel = batch[judged[batch]]
            image = covered[index]
            for du in range(-radius[index] + 1, radius[index]):
                for dv in range(-radius[index] + 1, radius[index]):
                    uu = np.clip(u[sel] + du, 0, image.shape[1] - 1)
                    vv = np.clip(v[sel] + dv, 0, image.shape[0] - 1)
                    image[vv, uu] = True
            shares[row, index] = float((image & view.mask).sum()) / totals[index]
    # The lowest top that explains the outlines as well as the whole hull does (a few edge
    # pixels of a small outline may never be explained: segmentation and pose disagree by a
    # pixel), and never needs more than ``top_share``.
    needed = np.minimum(shares[-1] - cfg.top_slack, cfg.top_share)
    enough = np.all(shares >= needed, axis=1)
    top_z = float(levels[int(np.argmax(enough))] * voxel)
    in_object = keep & (grid[:, 2] <= top_z + voxel / 2)
    obj = grid[in_object]
    above = obj[obj[:, 2] >= support_z - cfg.below_support_m]
    bottom = max(float(above[:, 2].min()) if len(above) else support_z, support_z)
    top = float(top_z + voxel / 2)
    # The hull is larger than the object (phantom wedges where every outline still covers
    # empty space), but its slice at mid height is grown about equally on both sides, so it
    # gives an unbiased start. The final shape is fitted to the outlines themselves.
    middle = (top + bottom) / 2
    slice_points = above[np.abs(above[:, 2] - middle) <= voxel]
    centre_xy, size_xy, yaw = _extent(slice_points if len(slice_points) >= 10 else above)
    fit = _SilhouetteFit(views, bottom)
    box, box_iou = np.zeros(6), -1.0
    for turn in (0.0, 30.0, -30.0, 60.0):  # the slice's yaw is only a rough guide
        start = np.array([*centre_xy, *(0.8 * size_xy + 0.004), np.radians(yaw + turn), top])
        candidate, candidate_iou = fit.fit(
            "box", start, np.array([0.004, 0.004, 0.006, 0.006, np.radians(8.0), 0.004])
        )
        if candidate_iou > box_iou:
            box, box_iou = candidate, candidate_iou
    round_radius = 0.2 * float(size_xy.sum()) + 0.002
    round_fit, round_iou = fit.fit(
        "round",
        np.array([*centre_xy, round_radius, round_radius, top]),
        np.array([0.004, 0.004, 0.004, 0.004, 0.004]),
    )
    diameters = None
    outline = _shape_points("box", box, bottom)
    if round_iou > box_iou:
        outline = _shape_points("round", round_fit, bottom)
        shape, iou = "round", round_iou
        centre_xy, top = round_fit[:2], float(round_fit[4])
        diameters = (2 * float(round_fit[2]), 2 * float(round_fit[3]))
        size_xy, yaw = np.full(2, max(diameters)), 0.0
    else:
        shape, iou = "box", box_iou
        centre_xy, top = box[:2], float(box[5])
        size_xy, yaw = np.abs(box[2:4]), float(np.degrees(box[4]))
        if size_xy[1] > size_xy[0]:
            size_xy, yaw = size_xy[::-1], yaw + 90.0
        yaw = (yaw + 90.0) % 180.0 - 90.0
    centre = np.array([centre_xy[0], centre_xy[1], (top + bottom) / 2])
    warnings = []
    gap = ray_gap(views)
    if top >= support_z + cfg.max_height_m - voxel:
        warnings.append(
            "the top reaches the search limit; the object may be taller or partly hidden"
        )
    slant = max(_slant_deg(view.camera, centre) for view in views)
    if slant < STEEP_VIEW_DEG:
        warnings.append(
            f"every view looks steeply down (at most {slant:.0f} deg from vertical): the height "
            "is poorly measured; add a view from the side"
        )
    if iou < 0.8:
        warnings.append(
            f"the outlines fit a {shape} poorly (IoU {iou:.2f}); size and centre are approximate"
        )
    return HullMeasurement(
        center=centre,
        size=np.array([size_xy[0], size_xy[1], top - bottom]),
        yaw_deg=yaw,
        top_z=top,
        bottom_z=bottom,
        points=above,
        views_used=[view.camera.name for view in views],
        single_view=False,
        gap_m=gap,
        warnings=warnings,
        shape=shape,
        fit_iou=iou,
        diameters=diameters,
        outline=outline,
    )


#: The least height a single view reports (m): a sheet on the table.
MIN_HEIGHT_M = 0.002
#: What a single view's warning says of its height, by where it came from.
_HEIGHT_WARNINGS = {
    "given": "measured from one view with the given height ({height:.3f} m); its place rests "
    "on that height",
    "depth": "measured from one view and its depth ({height:.3f} m high, a few mm off); "
    "confirm close up before precise contact",
}


def _single_view(
    view: HullView, support_z: float, height: float | None, height_from: str
) -> HullMeasurement:
    rays = _outline_rays(view, FOOTPRINT_PIXELS)
    source = height_from
    if height is not None:
        height = max(float(height), MIN_HEIGHT_M)
        warnings = [_HEIGHT_WARNINGS[source].format(height=height)]
    if height is None:
        footprint = _on_level(*rays, support_z)
        if len(footprint) == 0:
            raise ValueError("the outline's rays do not reach the support plane")
        centre_xy, size_xy, yaw = _extent(footprint)
        # The ray footprint of a solid object is stretched away from the camera; a common guess
        # is an object about as tall as it is wide.
        source = "guess"
        height = float(min(size_xy))
        warnings = [
            "measured from one view: the height is a guess and the footprint is stretched away "
            "from the camera; measure from a second view before any contact move"
        ]
    else:
        footprint = _on_level(*rays, support_z + height / 2)
        if len(footprint) == 0:
            raise ValueError("the outline's rays do not reach the object's middle height")
        centre_xy, size_xy, yaw = _extent(footprint)
    centre = np.array([centre_xy[0], centre_xy[1], support_z + height / 2])
    return HullMeasurement(
        center=centre,
        size=np.array([size_xy[0], size_xy[1], height]),
        yaw_deg=yaw,
        top_z=support_z + height,
        bottom_z=support_z,
        points=footprint,
        views_used=[view.camera.name],
        single_view=True,
        gap_m=None,
        warnings=warnings,
        outline=_shape_points(
            "box",
            np.array([*centre_xy, *size_xy, np.radians(yaw), support_z + height]),
            support_z,
        ),
        height_from=source,
    )


#: Outlines whose pixels are more than this share blind (the robot's own arm) are the robot.
MAX_BLIND_SHARE = 0.5
#: Outlines in different cameras are one object when their centre rays pass this close (m).
MATCH_GAP_M = 0.04


def seen_view(
    camera: CameraView,
    mask: NDArray[np.bool_] | NDArray[np.uint8],
    blind: BoolImage | None = None,
    max_blind_share: float = MAX_BLIND_SHARE,
) -> HullView | None:
    """An outline as a view the hull can judge from, None when it is empty or mostly blind.

    Blind pixels (the robot's own arm, say) are taken out of the outline and kept as blind.
    """
    pixels = np.asarray(mask).astype(bool)
    area = int(pixels.sum())
    if area == 0:
        return None
    if blind is None:
        return HullView(camera, pixels)
    if int((pixels & blind).sum()) > max_blind_share * area:
        return None
    return HullView(camera, pixels & ~blind, blind)


def outline_centre(view: HullView) -> FloatArray:
    """The mean pixel ``(u, v)`` of a view's outline."""
    rows, cols = np.nonzero(view.mask)
    return np.array([cols.mean(), rows.mean()])


def ray_gap(views: Sequence[HullView]) -> float:
    """How far the rays through the views' outline centres pass from one point (m)."""
    rays = [view.camera.pixel_rays(outline_centre(view)) for view in views]
    return triangulate([o for o, _ in rays], [d for _, d in rays]).gap


def match_views(
    views: Sequence[HullView], first: str | None = None, max_gap_m: float = MATCH_GAP_M
) -> list[list[HullView]]:
    """Group outlines of one label from several cameras into objects, one camera's each.

    Cameras join in order: ``first`` (when it has outlines), then the one with the most.
    Each camera's outlines are assigned to the groups so far by the least total ray gap; an
    outline whose rays pass farther than ``max_gap_m`` from a group's starts its own.
    """
    by_camera: dict[str, list[HullView]] = {}
    for view in views:
        if view.mask.any():
            by_camera.setdefault(view.camera.name, []).append(view)
    order = sorted(by_camera, key=lambda name: (name != first, -len(by_camera[name])))
    if not order:
        return []
    groups: list[list[HullView]] = [[view] for view in by_camera[order[0]]]
    for name in order[1:]:
        candidates = by_camera[name]
        cost = np.full((len(groups), len(candidates)), 1e3)
        for g, group in enumerate(groups):
            for c, view in enumerate(candidates):
                cost[g, c] = ray_gap([*group, view])
        used = set()
        for g, c in zip(*linear_sum_assignment(cost), strict=True):
            if cost[g, c] < max_gap_m:
                groups[g].append(candidates[c])
                used.add(int(c))
        groups += [[view] for c, view in enumerate(candidates) if c not in used]
    return groups
