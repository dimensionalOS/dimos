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

"""Object fragments from masks lifted onto the depth surface.

A mask is painted on the color image. Each depth pixel is sent through the
depth intrinsics, into the color camera, and kept when it lands inside the
mask. The camera-to-world pose then puts those points on the mesh.

Frames of the same object merge by volume overlap: the share of the new
observation's voxels that already sit in a fragment. Khronos associates by
volume overlap and does not print the cutoff, so the cutoff is configuration.
Overlap against the growing fragment would shrink if it were an IoU with the
whole fragment, so the score is the share of the new voxels. When two
fragments both overlap and the scores are close, the stored feature picks
one. A feature by itself does not merge anything.

Floor, ceiling, and large flat walls are not objects. A fragment receives a
persistent id after 15 observations. Promoted fragments then enter the
deformation graph in ``deform``.

``ObjectFront`` is the frame loop. The metric map grows on its own. A surface
cut is a slow resegment of the current mesh (OneFormer). Between cuts, depth
only counts on the last cut's masks. When a cut arrives, each new instance
votes its voxels against an inverted index of the old tracks instead of
testing all instance-track pairs. OneFormer instance numbers are not ids.

``DepthIndex`` is the incremental structure. Every depth frame writes one
posting per occupied voxel (frame index and point count). Between cuts, the
same frame also increments the active tracks. A cut matches geometry, keeps
counts on matched tracks, and seeds only brand-new tracks from the index.
Fifteen observations assign the id and keep the pose of the first frame that
counted. A re-cut that misses a track parks it; a later cut can pick it up.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from dimos.mapping.metric.surface import DEPTH_TRUNC_M, MIN_DEPTH_M

# Voxels kept for the overlay. The overlap test is coarser.
POINT_VOXEL_M = 0.02
OVERLAP_VOXEL_M = 0.05
# Share of the new observation already explained by one fragment.
# The paper does not print this cutoff.
NEW_OVERLAP_MIN = 0.3
# Khronos associates by volume IoU. The paper does not print the cutoff.
IOU_MIN = 0.3
# Two overlaps within this band are a tie, broken by the feature.
OVERLAP_TIE_GAP = 0.05
MIN_POINTS = 30
# Khronos drops a fragment with fewer observations than this.
PERSISTENT_OBSERVATIONS = 15
MIN_MASK_PIXELS = 400
# A smaller mask mostly inside a larger one is a part of that object.
CONTAINED_FRACTION = 0.7
FLOOR_THICKNESS_M = 0.12
FLOOR_BAND_M = 0.2
LEVEL_AREA_M2 = 0.6
CEILING_CLEARANCE_M = 1.5
WALL_THIN_M = 0.15
WALL_TALL_M = 0.8
WALL_LONG_M = 1.2
# A tall upright sheet inside a mask is the wall, even when the mask also
# holds a table. These cutoffs are configuration. The papers do not print them.
_WALL_BAND_M = 0.05
_WALL_MIN_FRACTION = 0.25
_WALL_MIN_HEIGHT_M = 0.9
_PACK_BIAS = 1_000_000
_PACK_STRIDE = 2_000_003


@dataclass
class Fragment:
    """One object inside the active window. ``place`` is an index, or -1."""

    points: NDArray[np.float64]
    feature_sum: NDArray[np.float64]
    feature_count: int
    obs_count: int
    place: int = -1

    def mean_feature(self) -> NDArray[np.float64] | None:
        if self.feature_count == 0:
            return None
        mean = self.feature_sum / self.feature_count
        norm = float(np.linalg.norm(mean))
        if norm == 0.0:
            return None
        return mean / norm


class FragmentSet:
    """Greedy overlap association for one walk."""

    def __init__(
        self,
        *,
        overlap_voxel_m: float = OVERLAP_VOXEL_M,
        point_voxel_m: float = POINT_VOXEL_M,
        min_overlap: float = NEW_OVERLAP_MIN,
        tie_gap: float = OVERLAP_TIE_GAP,
        score: str = "new",
        peel: bool = True,
    ) -> None:
        if overlap_voxel_m <= 0 or point_voxel_m <= 0 or min_overlap <= 0 or tie_gap < 0:
            raise ValueError("overlap settings must be positive")
        if score not in {"new", "iou"}:
            raise ValueError("score must be new or iou")
        self._overlap_voxel_m = overlap_voxel_m
        self._point_voxel_m = point_voxel_m
        self._min_overlap = min_overlap
        self._tie_gap = tie_gap
        self._score = score
        self._peel = peel
        self._items: list[Fragment] = []
        self._width: int | None = None
        # 5 cm voxel -> fragment ids that contain it. A new mask only meets
        # fragments that share one of its voxels.
        self._bins: dict[int, list[int]] = {}
        self._owned: list[set[int]] = []
        self._counts: list[int] = []

    @property
    def fragments(self) -> tuple[Fragment, ...]:
        return tuple(self._items)

    def add(self, points: NDArray[np.float64], feature: NDArray[np.float64] | None = None) -> None:
        """Merge ``points`` into the best overlapping fragment, or start one."""
        incoming = without_upright_sheet(points) if self._peel else points
        centers = _voxel_centers(incoming, self._point_voxel_m)
        if len(centers) == 0:
            return
        vector = _feature(feature)
        if vector is not None:
            if self._width is None:
                self._width = int(vector.shape[0])
            elif vector.shape[0] != self._width:
                raise ValueError("feature width changed")
        keys = _overlap_pack(centers, self._overlap_voxel_m)
        chosen = self._best_overlap(keys, vector)
        if chosen is None:
            self._items.append(_new_fragment(centers, vector))
            self._owned.append(set())
            self._counts.append(0)
            self._include(len(self._items) - 1, keys)
            return
        item = self._items[chosen]
        stacked = np.vstack((item.points, centers))
        if self._peel:
            stacked = without_upright_sheet(stacked)
        merged = _voxel_centers(stacked, self._point_voxel_m)
        if len(merged) == 0:
            self._drop(chosen)
            return
        item.points = merged
        item.obs_count += 1
        if vector is not None:
            if item.feature_count == 0:
                item.feature_sum = vector.copy()
            else:
                item.feature_sum = item.feature_sum + vector
            item.feature_count += 1
        if self._peel:
            self._replace(chosen, _overlap_pack(merged, self._overlap_voxel_m))
        else:
            self._include(chosen, keys)

    def _best_overlap(
        self, keys: NDArray[np.int64], feature: NDArray[np.float64] | None
    ) -> int | None:
        """Fragment with the best overlap, or None when nothing clears the cutoff."""
        new_count = len(keys)
        if new_count == 0 or not self._items:
            return None
        hits: dict[int, int] = {}
        for key in keys.tolist():
            for owner in self._bins.get(int(key), ()):
                hits[owner] = hits.get(owner, 0) + 1
        scores: dict[int, float] = {}
        for owner, shared in hits.items():
            if self._score == "iou":
                union = new_count + self._counts[owner] - shared
                score = 0.0 if union == 0 else shared / union
            else:
                score = shared / new_count
            if score >= self._min_overlap:
                scores[owner] = score
        if not scores:
            return None
        best = min(scores, key=lambda index: (-scores[index], index))
        close = sorted(
            index for index, score in scores.items() if scores[best] - score <= self._tie_gap
        )
        if feature is None or len(close) == 1:
            return best
        return _by_feature(self._items, close, feature)

    def _include(self, index: int, keys: NDArray[np.int64]) -> None:
        owned = self._owned[index]
        for key in keys.tolist():
            packed = int(key)
            if packed in owned:
                continue
            owned.add(packed)
            self._counts[index] += 1
            self._bins.setdefault(packed, []).append(index)

    def _replace(self, index: int, keys: NDArray[np.int64]) -> None:
        for packed in self._owned[index]:
            bucket = self._bins[packed]
            bucket.remove(index)
            if not bucket:
                del self._bins[packed]
        self._owned[index] = set()
        self._counts[index] = 0
        self._include(index, keys)

    def _drop(self, index: int) -> None:
        self._replace(index, np.zeros(0, dtype=np.int64))
        del self._items[index]
        del self._owned[index]
        del self._counts[index]
        self._bins = {}
        self._owned = [set() for _ in self._items]
        self._counts = [0 for _ in self._items]
        for item_index, item in enumerate(self._items):
            self._include(item_index, _overlap_pack(item.points, self._overlap_voxel_m))

    def assign_places(self, places: NDArray[np.float64]) -> None:
        """Hang each fragment on the nearest place."""
        if len(self._items) == 0 or len(places) == 0:
            return
        centroids = np.stack([item.points.mean(axis=0) for item in self._items])
        distances = np.linalg.norm(centroids[:, None, :] - places[None, :, :], axis=2)
        nearest = np.argmin(distances, axis=1)
        for item, index in zip(self._items, nearest, strict=True):
            item.place = int(index)


def lift_mask(
    mask: NDArray[np.bool_],
    depth_m: NDArray[np.float32],
    depth_intrinsic: NDArray[np.float64],
    color_intrinsic: NDArray[np.float64],
    pose: NDArray[np.float64],
    depth_extrinsic: NDArray[np.float64] | None = None,
    color_extrinsic: NDArray[np.float64] | None = None,
) -> NDArray[np.float64]:
    """World points for the depth pixels that fall inside ``mask``.

    ``pose`` is camera-to-world. Depth outside 0.4 m to 5 m is ignored, the
    same band the surface uses. Extrinsics take each camera into the pose
    frame. A missing extrinsic is identity.
    """
    if depth_extrinsic is None:
        depth_extrinsic = np.eye(4, dtype=np.float64)
    if color_extrinsic is None:
        color_extrinsic = np.eye(4, dtype=np.float64)
    depth_to_color = np.linalg.inv(color_extrinsic) @ depth_extrinsic

    height, width = depth_m.shape
    columns, rows = np.meshgrid(np.arange(width), np.arange(height))
    z = depth_m.astype(np.float64)
    valid = (z >= MIN_DEPTH_M) & (z <= DEPTH_TRUNC_M)
    x = np.zeros_like(z)
    y = np.zeros_like(z)
    x[valid] = (columns[valid] - depth_intrinsic[0, 2]) * z[valid] / depth_intrinsic[0, 0]
    y[valid] = (rows[valid] - depth_intrinsic[1, 2]) * z[valid] / depth_intrinsic[1, 1]
    homogeneous = np.stack((x, y, z, np.ones_like(z)), axis=-1)
    mapped = homogeneous @ depth_to_color.T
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
    color_h, color_w = mask.shape
    inside = valid & (ui >= 0) & (ui < color_w) & (vi >= 0) & (vi < color_h)
    chosen = np.zeros(valid.shape, dtype=bool)
    chosen[inside] = mask[vi[inside], ui[inside]]
    count = int(chosen.sum())
    if count == 0:
        return np.zeros((0, 3), dtype=np.float64)
    camera = np.stack((x[chosen], y[chosen], z[chosen], np.ones(count)), axis=-1)
    return (camera @ pose.T)[:, :3]


def unproject_depth(
    depth_m: NDArray[np.float32],
    depth_intrinsic: NDArray[np.float64],
    pose: NDArray[np.float64],
    depth_extrinsic: NDArray[np.float64] | None = None,
) -> NDArray[np.float64]:
    """World points for every depth pixel in the 0.4 m to 5 m band.

    ``pose`` is camera-to-world. A missing extrinsic is identity. This is the
    depth frame used to count observations, with no color mask.
    """
    if depth_extrinsic is None:
        depth_extrinsic = np.eye(4, dtype=np.float64)
    height, width = depth_m.shape
    columns, rows = np.meshgrid(np.arange(width), np.arange(height))
    z = depth_m.astype(np.float64)
    valid = (z >= MIN_DEPTH_M) & (z <= DEPTH_TRUNC_M)
    if not np.any(valid):
        return np.zeros((0, 3), dtype=np.float64)
    x = (columns[valid] - depth_intrinsic[0, 2]) * z[valid] / depth_intrinsic[0, 0]
    y = (rows[valid] - depth_intrinsic[1, 2]) * z[valid] / depth_intrinsic[1, 1]
    camera = np.stack((x, y, z[valid], np.ones(int(valid.sum()))), axis=-1)
    local = camera @ depth_extrinsic.T
    return (local @ pose.T)[:, :3]


def keep_largest_masks(
    masks: list[NDArray[np.bool_]],
    *,
    min_pixels: int = MIN_MASK_PIXELS,
    contained: float = CONTAINED_FRACTION,
) -> list[NDArray[np.bool_]]:
    """Drop tiny masks and masks that sit inside a larger one."""
    ranked = sorted(masks, key=lambda item: int(item.sum()), reverse=True)
    kept: list[NDArray[np.bool_]] = []
    kept_small: list[NDArray[np.bool_]] = []
    for mask in ranked:
        area = int(mask.sum())
        if area < min_pixels:
            break
        step = 1 if min(mask.shape) < 32 else 8
        small = np.ascontiguousarray(mask[::step, ::step])
        small_area = int(small.sum())
        if small_area == 0:
            continue
        inside = False
        for bigger in kept_small:
            share = float(np.count_nonzero(small & bigger)) / float(small_area)
            if share >= contained:
                inside = True
                break
        if not inside:
            kept.append(mask)
            kept_small.append(small)
    return kept


def is_background_surface(points: NDArray[np.float64], floor_z: float) -> bool:
    """True for a floor, a ceiling, or a large flat wall.

    The thickness, area, and height cutoffs are configuration. The papers
    do not print them.
    """
    if len(points) < MIN_POINTS:
        return True
    span = points.max(axis=0) - points.min(axis=0)
    area = float(span[0] * span[1])
    median_z = float(np.median(points[:, 2]))
    if (
        span[2] < FLOOR_THICKNESS_M
        and area >= LEVEL_AREA_M2
        and (median_z <= floor_z + FLOOR_BAND_M or median_z >= floor_z + CEILING_CLEARANCE_M)
    ):
        return True
    thin, _mid, long, thin_axis = _principal_spans(points)
    # A wall is an upright sheet. One frame often sees only a short strip of it,
    # so the height in this cloud is not required. Floor and ceiling are handled
    # above. These surfaces stay out of the object merge.
    return bool(thin <= WALL_THIN_M and long >= WALL_LONG_M and abs(float(thin_axis[2])) < 0.5)


def _thin_xy_axis(horizontal: NDArray[np.float64]) -> NDArray[np.float64]:
    centered = horizontal - horizontal.mean(axis=0)
    _, _, axes = np.linalg.svd(centered, full_matrices=False)
    return axes[-1]


def _drop_one_upright_sheet(points: NDArray[np.float64]) -> NDArray[np.float64]:
    """Drop the densest tall vertical sheet, if one is glued onto the cloud."""
    if len(points) < MIN_POINTS:
        return points
    if float(points[:, 2].max() - points[:, 2].min()) < _WALL_MIN_HEIGHT_M:
        return points
    horizontal = points[:, :2]
    projection = horizontal @ _thin_xy_axis(horizontal)
    bins = np.floor(projection / _WALL_BAND_M).astype(np.int64)
    # The wall is the densest slice. A table in front pulls the centroid off it,
    # and a slightly tilted axis smears one wall across several bins.
    mode = np.bincount(bins - bins.min()).argmax() + bins.min()
    center = (float(mode) + 0.5) * _WALL_BAND_M
    seed = np.abs(projection - center) <= _WALL_BAND_M
    if int(seed.sum()) < MIN_POINTS:
        return points
    seed_xy = horizontal[seed]
    normal = _thin_xy_axis(seed_xy)
    on_sheet = np.abs((horizontal - seed_xy.mean(axis=0)) @ normal) <= _WALL_BAND_M
    if float(on_sheet.mean()) < _WALL_MIN_FRACTION:
        return points
    sheet = points[on_sheet]
    if float(sheet[:, 2].max() - sheet[:, 2].min()) < _WALL_MIN_HEIGHT_M:
        return points
    kept = points[~on_sheet]
    if len(kept) < MIN_POINTS:
        return np.zeros((0, 3), dtype=np.float64)
    return kept


def without_upright_sheet(points: NDArray[np.float64]) -> NDArray[np.float64]:
    """Drop tall vertical sheets glued onto an object mask.

    SAM often returns one mask for the wall and the table in front of it.
    Each sheet is the thin upright set. Points off that sheet stay.
    """
    current = points
    for _ in range(4):
        kept = _drop_one_upright_sheet(current)
        if len(kept) == len(current):
            return current
        current = kept
    return current


def paint_mesh(
    vertices: NDArray[np.float64],
    fragments: tuple[Fragment, ...] | list[Fragment],
    *,
    voxel_m: float = POINT_VOXEL_M,
) -> tuple[NDArray[np.uint8], NDArray[np.uint8]]:
    """Per-vertex overlay color and a 0/255 mask of vertices that belong to one."""
    colors = np.zeros((len(vertices), 3), dtype=np.uint8)
    painted = np.zeros(len(vertices), dtype=np.uint8)
    if len(vertices) == 0 or len(fragments) == 0:
        return colors, painted
    packed_parts: list[NDArray[np.int64]] = []
    owner_parts: list[NDArray[np.int32]] = []
    for index, fragment in enumerate(fragments):
        if len(fragment.points) == 0:
            continue
        keys = np.unique(np.floor(fragment.points / voxel_m).astype(np.int64), axis=0)
        packed_parts.append(_pack(keys))
        owner_parts.append(np.full(len(keys), index, dtype=np.int32))
    if not packed_parts:
        return colors, painted
    packed = np.concatenate(packed_parts)
    owners = np.concatenate(owner_parts)
    sizes = np.array([len(fragment.points) for fragment in fragments], dtype=np.int32)
    # The smaller fragment keeps a voxel both of them cover, so a table
    # painted on top of a wall stays the table's color.
    order = np.lexsort((sizes[owners], packed))
    packed = packed[order]
    owners = owners[order]
    first = np.empty(len(packed), dtype=bool)
    first[0] = True
    first[1:] = packed[1:] != packed[:-1]
    packed = packed[first]
    owners = owners[first]
    vertex_keys = _pack(np.floor(vertices / voxel_m).astype(np.int64))
    position = np.searchsorted(packed, vertex_keys)
    position = np.clip(position, 0, len(packed) - 1)
    hit = packed[position] == vertex_keys
    palette = _palette(len(fragments))
    colors[hit] = palette[owners[position[hit]]]
    painted[hit] = 255
    return colors, painted


@dataclass(frozen=True)
class Promoted:
    """A fragment that reached the observation count.

    List order is the id. ``first_pose`` is the camera-to-world pose of the
    first frame that counted, and ``first_frame`` is that frame's index.
    """

    instance: int
    obs_count: int
    first_pose: NDArray[np.float64]
    first_frame: int


def promote_instances(
    surface: NDArray[np.float64],
    instances: NDArray[np.int64],
    frames: Sequence[tuple[NDArray[np.float64], NDArray[np.float64], int]],
    *,
    voxel_m: float = OVERLAP_VOXEL_M,
    min_points: int = MIN_POINTS,
    required: int = PERSISTENT_OBSERVATIONS,
) -> tuple[list[Promoted], NDArray[np.int32]]:
    """Count frames whose depth points land on each instance.

    A frame counts once when at least ``min_points`` of its depth points fall
    in that instance's voxels. Fewer than ``required`` observations are not
    promoted. The returned counts are indexed by instance id.
    """
    if voxel_m <= 0 or min_points < 1 or required < 1:
        raise ValueError("observation settings must be positive")
    surface = np.asarray(surface, dtype=np.float64)
    instances = np.asarray(instances, dtype=np.int64)
    if len(surface) != len(instances):
        raise ValueError("surface and instances must have the same length")
    labeled = instances >= 0
    width = int(instances[labeled].max()) + 1 if np.any(labeled) else 0
    counts = np.zeros(width, dtype=np.int32)
    if width == 0:
        return [], counts
    keys, winners = _instance_voxels(surface[labeled], instances[labeled], voxel_m)
    first_pose: dict[int, NDArray[np.float64]] = {}
    first_frame: dict[int, int] = {}
    promoted: list[int] = []
    for points, pose, frame_index in frames:
        points = np.asarray(points, dtype=np.float64)
        if len(points) == 0 or len(keys) == 0:
            continue
        queried = _as_void(np.floor(points / voxel_m).astype(np.int64))
        position = np.searchsorted(keys, queried)
        position = np.clip(position, 0, len(keys) - 1)
        hit = keys[position] == queried
        if not np.any(hit):
            continue
        tallies = np.bincount(winners[position[hit]], minlength=width)
        for instance in np.flatnonzero(tallies >= min_points):
            instance = int(instance)
            counts[instance] += 1
            if counts[instance] == 1:
                first_pose[instance] = np.array(pose, dtype=np.float64, copy=True)
                first_frame[instance] = int(frame_index)
            if counts[instance] == required:
                promoted.append(instance)
    return [
        Promoted(instance, int(counts[instance]), first_pose[instance], first_frame[instance])
        for instance in promoted
    ], counts


@dataclass
class ObjectTrack:
    """One object being counted. ``persistent_id`` is -1 until 15 observations."""

    points: NDArray[np.float64]
    obs_count: int
    first_pose: NDArray[np.float64]
    first_frame: int
    last_pose: NDArray[np.float64]
    last_frame: int
    persistent_id: int
    semantic: int = -1
    active: bool = True


class DepthIndex:
    """Per-voxel depth postings. One add per frame; cuts read, they do not replay."""

    def __init__(self, *, voxel_m: float = OVERLAP_VOXEL_M) -> None:
        if voxel_m <= 0:
            raise ValueError("voxel size must be positive")
        self._voxel_m = voxel_m
        self._postings: dict[bytes, list[tuple[int, int]]] = {}
        self._poses: dict[int, NDArray[np.float64]] = {}

    def add(self, points: NDArray[np.float64], pose: NDArray[np.float64], frame_index: int) -> None:
        """Record this depth frame's occupied voxels and their point counts."""
        points = np.asarray(points, dtype=np.float64)
        pose = np.array(pose, dtype=np.float64, copy=True)
        if pose.shape != (4, 4):
            raise ValueError("pose must be 4x4")
        self._poses[int(frame_index)] = pose
        if len(points) == 0:
            return
        keys, counts = _voxel_counts(points, self._voxel_m)
        self.add_voxels(keys, counts, pose, frame_index)

    def add_voxels(
        self,
        keys: NDArray[np.void],
        counts: NDArray[np.intp],
        pose: NDArray[np.float64],
        frame_index: int,
    ) -> None:
        self._poses[int(frame_index)] = np.array(pose, copy=True)
        frame = int(frame_index)
        for key, count in zip(keys, counts, strict=True):
            posting = self._postings.setdefault(key.tobytes(), [])
            posting.append((frame, int(count)))

    def tally(
        self, points: NDArray[np.float64], *, min_points: int = MIN_POINTS
    ) -> tuple[int, NDArray[np.float64], int, NDArray[np.float64], int]:
        """Observation count and the first and last poses that counted."""
        if min_points < 1:
            raise ValueError("min_points must be positive")
        empty = np.zeros((4, 4), dtype=np.float64)
        points = np.asarray(points, dtype=np.float64)
        if len(points) == 0:
            return 0, empty, -1, empty, -1
        keys = np.unique(_as_void(np.floor(points / self._voxel_m).astype(np.int64)))
        totals: dict[int, int] = {}
        for key in keys:
            for frame, count in self._postings.get(key.tobytes(), ()):
                totals[frame] = totals.get(frame, 0) + count
        hit = sorted(frame for frame, count in totals.items() if count >= min_points)
        if not hit:
            return 0, empty, -1, empty, -1
        first = hit[0]
        last = hit[-1]
        return (
            len(hit),
            np.array(self._poses[first], copy=True),
            first,
            np.array(self._poses[last], copy=True),
            last,
        )

    def tally_many(
        self,
        clouds: Sequence[NDArray[np.float64]],
        *,
        min_points: int = MIN_POINTS,
    ) -> list[tuple[int, NDArray[np.float64], int, NDArray[np.float64], int]]:
        """Count every cloud in one pass over the postings."""
        if min_points < 1:
            raise ValueError("min_points must be positive")
        empty = np.zeros((4, 4), dtype=np.float64)
        if not clouds:
            return []
        owners: dict[bytes, list[int]] = {}
        for index, points in enumerate(clouds):
            points = np.asarray(points, dtype=np.float64)
            if len(points) == 0:
                continue
            keys = np.unique(_as_void(np.floor(points / self._voxel_m).astype(np.int64)))
            for key in keys:
                owners.setdefault(key.tobytes(), []).append(index)
        totals: list[dict[int, int]] = [{} for _ in clouds]
        for key, claimed in owners.items():
            for frame, count in self._postings.get(key, ()):
                for index in claimed:
                    bucket = totals[index]
                    bucket[frame] = bucket.get(frame, 0) + count
        out: list[tuple[int, NDArray[np.float64], int, NDArray[np.float64], int]] = []
        for bucket in totals:
            hit = sorted(frame for frame, count in bucket.items() if count >= min_points)
            if not hit:
                out.append((0, empty, -1, empty, -1))
                continue
            first = hit[0]
            last = hit[-1]
            out.append(
                (
                    len(hit),
                    np.array(self._poses[first], copy=True),
                    first,
                    np.array(self._poses[last], copy=True),
                    last,
                )
            )
        return out


class ObjectFront:
    """Count depth frames on the latest surface cut, and keep ids across cuts."""

    def __init__(
        self,
        *,
        voxel_m: float = OVERLAP_VOXEL_M,
        min_overlap: float = NEW_OVERLAP_MIN,
        min_points: int = MIN_POINTS,
        required: int = PERSISTENT_OBSERVATIONS,
    ) -> None:
        if voxel_m <= 0 or min_overlap <= 0 or min_points < 1 or required < 1:
            raise ValueError("observation settings must be positive")
        self._voxel_m = voxel_m
        self._min_overlap = min_overlap
        self._min_points = min_points
        self._required = required
        self._next_id = 0
        self.tracks: list[ObjectTrack] = []
        self._keys: NDArray[np.void] | None = None
        self._owners = np.zeros(0, dtype=np.int32)

    def retarget(
        self,
        surface: NDArray[np.float64],
        instances: NDArray[np.int64],
        semantic: NDArray[np.int64] | None = None,
    ) -> None:
        """Match a new cut onto the tracks. Instance integers are not ids.

        Old tracks are indexed by voxel once. Each new cloud looks up its
        voxels and votes instead of testing all instance-track pairs.
        """
        clouds, modes = _instance_clouds(surface, instances, semantic)
        old_keys, old_owners = _track_voxel_index(self.tracks, self._voxel_m)
        for track in self.tracks:
            track.active = False
        matched: dict[int, int] = {}
        used: set[int] = set()
        pairs: list[tuple[float, int, int]] = []
        track_count = len(self.tracks)
        if old_keys is not None and track_count > 0:
            for new_index, cloud in enumerate(clouds):
                keys = _unique_void_voxels(cloud, self._voxel_m)
                if len(keys) == 0:
                    continue
                votes = _voxel_votes(keys, old_keys, old_owners, track_count)
                for track_index in np.flatnonzero(votes):
                    score = float(votes[int(track_index)]) / float(len(keys))
                    if score >= self._min_overlap:
                        pairs.append((score, new_index, int(track_index)))
        pairs.sort(key=lambda item: (-item[0], item[2], item[1]))
        claimed: set[int] = set()
        for _score, new_index, track_index in pairs:
            if new_index in claimed or track_index in used:
                continue
            claimed.add(new_index)
            used.add(track_index)
            matched[new_index] = track_index
        for new_index, track_index in matched.items():
            track = self.tracks[track_index]
            track.points = clouds[new_index]
            track.semantic = modes[new_index]
            track.active = True
        for new_index, cloud in enumerate(clouds):
            if new_index in matched:
                continue
            self.tracks.append(
                ObjectTrack(
                    cloud,
                    0,
                    np.zeros((4, 4), dtype=np.float64),
                    -1,
                    np.zeros((4, 4), dtype=np.float64),
                    -1,
                    -1,
                    modes[new_index],
                    True,
                )
            )
        self._bind()

    def refresh(self, index: DepthIndex, changed: Iterable[int] | None = None) -> None:
        """Seed brand-new active tracks from the depth index.

        Tracks that already have a count keep it: they were matched across the
        cut or were counted between cuts. Only clouds that start at zero read
        the index, so a long walk stays linear in the number of new instances.
        """
        candidates = self.tracks if changed is None else (self.tracks[i] for i in changed)
        fresh = [track for track in candidates if track.active and track.obs_count == 0]
        if not fresh:
            return
        tallies = index.tally_many([track.points for track in fresh], min_points=self._min_points)
        for track, (obs_count, first_pose, first_frame, last_pose, last_frame) in zip(
            fresh, tallies, strict=True
        ):
            track.obs_count = obs_count
            track.first_pose = first_pose
            track.first_frame = first_frame
            track.last_pose = last_pose
            track.last_frame = last_frame
            if track.obs_count >= self._required and track.persistent_id < 0:
                track.persistent_id = self._next_id
                self._next_id += 1

    def observe(
        self, points: NDArray[np.float64], pose: NDArray[np.float64], frame_index: int
    ) -> None:
        """Count this depth frame on the tracks from the latest cut."""
        if self._keys is None or len(self._keys) == 0:
            return
        points = np.asarray(points, dtype=np.float64)
        if len(points) == 0:
            return
        pose = np.array(pose, dtype=np.float64, copy=True)
        if pose.shape != (4, 4):
            raise ValueError("pose must be 4x4")
        queried = _as_void(np.floor(points / self._voxel_m).astype(np.int64))
        position = np.clip(np.searchsorted(self._keys, queried), 0, len(self._keys) - 1)
        hit = self._keys[position] == queried
        if not np.any(hit):
            return
        tallies = np.bincount(self._owners[position[hit]], minlength=len(self.tracks))
        self._record_hits(np.flatnonzero(tallies >= self._min_points), pose, frame_index)

    def _record_hits(
        self, hits: Iterable[int | np.integer], pose: NDArray[np.float64], frame_index: int
    ) -> None:
        for index in hits:
            track = self.tracks[int(index)]
            track.obs_count += 1
            if track.obs_count == 1:
                track.first_pose = np.array(pose, copy=True)
                track.first_frame = int(frame_index)
            track.last_pose = np.array(pose, copy=True)
            track.last_frame = int(frame_index)
            if track.obs_count == self._required and track.persistent_id < 0:
                track.persistent_id = self._next_id
                self._next_id += 1

    def _bind(self) -> None:
        packed: list[NDArray[np.void]] = []
        owners: list[NDArray[np.int32]] = []
        size_of = np.zeros(len(self.tracks), dtype=np.int32)
        for index, track in enumerate(self.tracks):
            if not track.active or len(track.points) == 0:
                continue
            coords = np.unique(np.floor(track.points / self._voxel_m).astype(np.int64), axis=0)
            packed.append(_as_void(coords))
            owners.append(np.full(len(coords), index, dtype=np.int32))
            size_of[index] = len(track.points)
        if not packed:
            self._keys = None
            self._owners = np.zeros(0, dtype=np.int32)
            return
        keys = np.concatenate(packed)
        owner = np.concatenate(owners)
        preferred = np.lexsort((owner, size_of[owner]))
        keys = keys[preferred]
        owner = owner[preferred]
        by_key = np.argsort(keys, kind="mergesort")
        keys = keys[by_key]
        owner = owner[by_key]
        change = np.empty(len(keys), dtype=bool)
        change[0] = True
        change[1:] = keys[1:] != keys[:-1]
        self._keys = keys[change]
        self._owners = owner[change]


class LocalObjectFront(ObjectFront):
    """Apply local labels without invalidating tracks that were outside the patch."""

    def __init__(self) -> None:
        super().__init__()
        self._by_voxel: dict[bytes, set[int]] = {}
        self._track_keys: list[set[bytes]] = []

    def retarget_patch(
        self,
        surface: NDArray[np.float64],
        instances: NDArray[np.int64],
        semantic: NDArray[np.int64],
        in_core: Callable[[NDArray[np.float64]], NDArray[np.bool_]],
    ) -> list[int]:
        if not np.any(in_core(surface)):
            return []
        clouds, modes = _instance_clouds(surface, instances, semantic)
        edits: dict[int, NDArray[np.float64]] = {}
        pairs: list[tuple[float, int, int]] = []
        for i, cloud in enumerate(clouds):
            core = cloud[in_core(cloud)]
            if not len(core):
                continue
            edits[i] = core
            keys = _unique_void_voxels(cloud, self._voxel_m)
            votes: dict[int, int] = {}
            for key in keys:
                owners = self._by_voxel.get(key.tobytes())
                if owners:
                    for track_id in owners:
                        votes[track_id] = votes.get(track_id, 0) + 1
            for track_id, count in votes.items():
                score = count / len(keys)
                if score >= self._min_overlap:
                    pairs.append((-score, track_id, i))
        matches: dict[int, int] = {}
        used: set[int] = set()
        for _, track_id, i in sorted(pairs):
            if i not in matches and track_id not in used:
                matches[i] = track_id
                used.add(track_id)
        changed: list[int] = []
        for i, core in edits.items():
            if i in matches:
                track_id = matches[i]
                track = self.tracks[track_id]
                track.points = np.concatenate((track.points[~in_core(track.points)], core))
                track.semantic = modes[i]
            else:
                track_id = len(self.tracks)
                self.tracks.append(
                    ObjectTrack(core, 0, np.zeros((4, 4)), -1, np.zeros((4, 4)), -1, -1, modes[i])
                )
                self._track_keys.append(set())
            keys = {
                key.tobytes()
                for key in _unique_void_voxels(self.tracks[track_id].points, self._voxel_m)
            }
            previous = self._track_keys[track_id]
            for key in previous - keys:
                owners = self._by_voxel[key]
                owners.remove(track_id)
                if not owners:
                    del self._by_voxel[key]
            for key in keys - previous:
                self._by_voxel.setdefault(key, set()).add(track_id)
            self._track_keys[track_id] = keys
            changed.append(track_id)
        return changed

    def observe(
        self, points: NDArray[np.float64], pose: NDArray[np.float64], frame_index: int
    ) -> None:
        if not self._by_voxel or not len(points):
            return
        if np.shape(pose) != (4, 4):
            raise ValueError("pose must be 4x4")
        keys, counts = _voxel_counts(points, self._voxel_m)
        self.observe_voxels(keys, counts, pose, frame_index)

    def observe_voxels(
        self,
        keys: NDArray[np.void],
        counts: NDArray[np.intp],
        pose: NDArray[np.float64],
        frame_index: int,
    ) -> None:
        if not self._by_voxel:
            return
        totals: dict[int, int] = {}
        for key, count in zip(keys, counts, strict=True):
            owners = self._by_voxel.get(key.tobytes())
            if owners:
                winner = min(owners, key=lambda i: (len(self.tracks[i].points), i))
                totals[winner] = totals.get(winner, 0) + int(count)
        self._record_hits(
            (i for i in sorted(totals) if totals[i] >= self._min_points), pose, frame_index
        )


def _voxel_counts(
    points: NDArray[np.float64], voxel_m: float
) -> tuple[NDArray[np.void], NDArray[np.intp]]:
    query = _as_void(np.floor(points / voxel_m).astype(np.int64))
    return np.unique(query, return_counts=True)


def _unique_void_voxels(points: NDArray[np.float64], voxel_m: float) -> NDArray[np.void]:
    points = np.asarray(points, dtype=np.float64)
    if len(points) == 0:
        return _as_void(np.zeros((0, 3), dtype=np.int64))
    return np.unique(_as_void(np.floor(points / voxel_m).astype(np.int64)))


def _track_voxel_index(
    tracks: Sequence[ObjectTrack], voxel_m: float
) -> tuple[NDArray[np.void] | None, NDArray[np.int32] | None]:
    """Sorted voxel keys for every track point cloud. One row per (voxel, track)."""
    packed: list[NDArray[np.void]] = []
    owners: list[NDArray[np.int32]] = []
    for index, track in enumerate(tracks):
        keys = _unique_void_voxels(track.points, voxel_m)
        if len(keys) == 0:
            continue
        packed.append(keys)
        owners.append(np.full(len(keys), index, dtype=np.int32))
    if not packed:
        return None, None
    keys = np.concatenate(packed)
    owner = np.concatenate(owners)
    order = np.argsort(keys, kind="mergesort")
    return keys[order], owner[order]


def _voxel_votes(
    query: NDArray[np.void],
    keys: NDArray[np.void],
    owners: NDArray[np.int32],
    track_count: int,
) -> NDArray[np.int32]:
    """Count how many query voxels sit in each track. Linear in query size."""
    votes = np.zeros(track_count, dtype=np.int32)
    if len(query) == 0 or len(keys) == 0:
        return votes
    left = np.searchsorted(keys, query, side="left")
    right = np.searchsorted(keys, query, side="right")
    for start, end in zip(left, right, strict=True):
        if start >= end:
            continue
        np.add.at(votes, owners[start:end], 1)
    return votes


def _instance_clouds(
    surface: NDArray[np.float64],
    instances: NDArray[np.int64],
    semantic: NDArray[np.int64] | None,
) -> tuple[list[NDArray[np.float64]], list[int]]:
    surface = np.asarray(surface, dtype=np.float64)
    instances = np.asarray(instances, dtype=np.int64)
    if len(surface) != len(instances):
        raise ValueError("surface and instances must have the same length")
    if semantic is not None:
        semantic = np.asarray(semantic, dtype=np.int64)
        if len(semantic) != len(surface):
            raise ValueError("semantic and surface must have the same length")
    labeled = instances >= 0
    if not np.any(labeled):
        return [], []
    order = np.argsort(instances[labeled], kind="mergesort")
    points = surface[labeled][order]
    labels = instances[labeled][order]
    change = np.empty(len(labels), dtype=bool)
    change[0] = True
    change[1:] = labels[1:] != labels[:-1]
    starts = np.flatnonzero(change)
    ends = np.r_[starts[1:], len(labels)]
    clouds = [
        np.array(points[start:end], copy=True) for start, end in zip(starts, ends, strict=True)
    ]
    if semantic is None:
        return clouds, [-1] * len(clouds)
    values = semantic[labeled][order]
    modes = [
        int(np.bincount(values[start:end].astype(np.int64)).argmax())
        for start, end in zip(starts, ends, strict=True)
    ]
    return clouds, modes


def _instance_voxels(
    points: NDArray[np.float64], instances: NDArray[np.int64], voxel_m: float
) -> tuple[NDArray[np.void], NDArray[np.int32]]:
    """One instance per voxel. A tie keeps the smaller instance index."""
    coords = np.floor(points / voxel_m).astype(np.int64)
    keys = _as_void(coords)
    order = np.argsort(keys, kind="mergesort")
    keys = keys[order]
    instances = instances[order]
    change = np.empty(len(keys), dtype=bool)
    change[0] = True
    change[1:] = keys[1:] != keys[:-1]
    starts = np.flatnonzero(change)
    ends = np.r_[starts[1:], len(keys)]
    winners = np.empty(len(starts), dtype=np.int32)
    for index, (start, end) in enumerate(zip(starts, ends, strict=True)):
        values, tallies = np.unique(instances[start:end], return_counts=True)
        winners[index] = values[int(np.argmax(tallies))]
    return keys[starts], winners


def _new_fragment(points: NDArray[np.float64], feature: NDArray[np.float64] | None) -> Fragment:
    if feature is None:
        return Fragment(points, np.zeros(0, dtype=np.float64), 0, 1)
    return Fragment(points, feature.copy(), 1, 1)


def _feature(feature: NDArray[np.float64] | None) -> NDArray[np.float64] | None:
    if feature is None:
        return None
    vector = np.asarray(feature, dtype=np.float64).reshape(-1)
    norm = float(np.linalg.norm(vector))
    if norm == 0.0:
        return None
    return vector / norm


def _by_feature(items: list[Fragment], indexes: list[int], feature: NDArray[np.float64]) -> int:
    best_index = indexes[0]
    best_score = -2.0
    for index in indexes:
        mean = items[index].mean_feature()
        score = -2.0 if mean is None else float(np.dot(mean, feature))
        if score > best_score:
            best_score = score
            best_index = index
    return best_index


def _principal_spans(
    points: NDArray[np.float64],
) -> tuple[float, float, float, NDArray[np.float64]]:
    centered = points - points.mean(axis=0)
    _, _, axes = np.linalg.svd(centered, full_matrices=False)
    projected = centered @ axes.T
    spans = projected.max(axis=0) - projected.min(axis=0)
    order = np.argsort(spans)
    return (
        float(spans[order[0]]),
        float(spans[order[1]]),
        float(spans[order[2]]),
        axes[int(order[0])],
    )


def _voxel_centers(points: NDArray[np.float64], voxel_m: float) -> NDArray[np.float64]:
    if len(points) == 0:
        return np.zeros((0, 3), dtype=np.float64)
    scaled = np.asarray(points, dtype=np.float64) / voxel_m
    keys = np.unique(np.floor(scaled).astype(np.int64), axis=0)
    return (keys.astype(np.float64) + 0.5) * voxel_m


def _overlap_pack(points: NDArray[np.float64], voxel_m: float) -> NDArray[np.int64]:
    if len(points) == 0:
        return np.zeros(0, dtype=np.int64)
    coords = np.unique(np.floor(points / voxel_m).astype(np.int64), axis=0)
    return _pack(coords)


def _overlap_keys(
    new_points: NDArray[np.float64], old_points: NDArray[np.float64], voxel_m: float
) -> tuple[int, int, int]:
    new_keys = np.unique(np.floor(new_points / voxel_m).astype(np.int64), axis=0)
    old_keys = np.unique(np.floor(old_points / voxel_m).astype(np.int64), axis=0)
    if len(new_keys) == 0 or len(old_keys) == 0:
        return 0, len(new_keys), len(old_keys)
    shared = np.intersect1d(_as_void(new_keys), _as_void(old_keys))
    return len(shared), len(new_keys), len(old_keys)


def _overlap_fraction(
    new_points: NDArray[np.float64], old_points: NDArray[np.float64], voxel_m: float
) -> float:
    shared, new_count, _old_count = _overlap_keys(new_points, old_points, voxel_m)
    if new_count == 0:
        return 0.0
    return float(shared) / float(new_count)


def _overlap_iou(
    new_points: NDArray[np.float64], old_points: NDArray[np.float64], voxel_m: float
) -> float:
    shared, new_count, old_count = _overlap_keys(new_points, old_points, voxel_m)
    union = new_count + old_count - shared
    if union == 0:
        return 0.0
    return float(shared) / float(union)


def _as_void(keys: NDArray[np.int64]) -> NDArray[np.void]:
    packed = np.ascontiguousarray(keys)
    return packed.view(np.dtype((np.void, packed.dtype.itemsize * packed.shape[1]))).ravel()


def _pack(keys: NDArray[np.int64]) -> NDArray[np.int64]:
    shifted = keys.astype(np.int64) + _PACK_BIAS
    return (shifted[:, 0] * _PACK_STRIDE + shifted[:, 1]) * _PACK_STRIDE + shifted[:, 2]


def _palette(count: int) -> NDArray[np.uint8]:
    colors = np.zeros((count, 3), dtype=np.uint8)
    for index in range(count):
        colors[index] = _hsv((index * 0.61803398875) % 1.0, 0.72, 0.95)
    return colors


def _hsv(hue: float, saturation: float, value: float) -> NDArray[np.uint8]:
    sector = int(hue * 6.0) % 6
    fraction = hue * 6.0 - int(hue * 6.0)
    remainder = value * (1.0 - saturation)
    fade_down = value * (1.0 - fraction * saturation)
    fade_up = value * (1.0 - (1.0 - fraction) * saturation)
    red, green, blue = (
        (value, fade_up, remainder),
        (fade_down, value, remainder),
        (remainder, value, fade_up),
        (remainder, fade_down, value),
        (fade_up, remainder, value),
        (value, remainder, fade_down),
    )[sector]
    return np.rint(np.array((red, green, blue)) * 255.0).astype(np.uint8)
