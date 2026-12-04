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

"""Places from the free-space skeleton.

Hydra grows an ESDF inside the active window: each free voxel stores its
distance to the nearest surface. The generalized Voronoi diagram is the set
of voxels that sit between two surfaces. Places are that skeleton, thinned
to a sparse graph. Skeleton regions that touch are linked. A straight line
that bends off the skeleton is split. Separate pieces are joined when the
straight walk stays in free space. An edge means that walk. A place farther
than the window radius from the camera is archived and not updated. Room
cutting, which prunes this same graph by distance-to-obstacle, is a later
step and is not done here.

The distance field is computed with a Euclidean transform on the observed
free voxels. Hydra's own code updates the field incrementally (a brushfire)
while the TSDF is integrated. The parent test is the same: a voxel is on the
skeleton only when it lies between two surface points. Hydra also drops
shallow angles with a θ-simplified medial axis; the paper does not print θ.
"""

from __future__ import annotations

from collections import deque

import numpy as np
from numpy.typing import NDArray
from scipy.ndimage import binary_dilation, distance_transform_edt

# The surface stays at the fusion voxel size. The distance field is coarser
# so the skeleton grid stays bounded; Hydra's example map voxel is 0.1 m.
ESDF_VOXEL_M = 0.05
# Hydra prints 0.4 m as the distance at which it merges place nodes.
MERGE_PLACE_M = 0.4
# Unit vectors toward two surfaces. Below -0.5 the angle at the voxel is
# wider than 120 degrees, so the voxel sits between facing surfaces.
# A corner is near 90 degrees and is not a place. Hydra writes this filter
# as a θ-simplified medial axis and does not print θ.
_MIN_PARENT_COS = -0.5
# A straight edge that leaves the skeleton by more than one distance-field
# voxel is split at the farthest skeleton voxel. The paper does not print
# this distance. A few passes match its "fixed number of iterations".
_SPLIT_VOXELS = 1.0
_SPLIT_PASSES = 4
_NEIGHBORS = tuple(
    (dx, dy, dz)
    for dx in (-1, 0, 1)
    for dy in (-1, 0, 1)
    for dz in (-1, 0, 1)
    if dx != 0 or dy != 0 or dz != 0
)
_MAX_VOXELS = 8_000_000
_DILATION = np.ones((3, 3, 3), dtype=bool)


def extract_places(
    surface: NDArray[np.float64],
    segments: NDArray[np.float64],
    camera: NDArray[np.float64],
    *,
    voxel_m: float = ESDF_VOXEL_M,
    clearance_m: float,
    window_radius_m: float,
    merge_m: float = MERGE_PLACE_M,
    bounds: tuple[NDArray[np.float64], NDArray[np.float64]] | None = None,
) -> tuple[NDArray[np.float64], NDArray[np.int32], NDArray[np.float64]]:
    """Return active places, edges, and places that have left the window.

    ``surface`` is one point per occupied voxel. ``segments`` has shape
    ``(N, 2, 3)``: each row is a camera origin and the point where that ray
    stops, one clearance before the hit. Only those rays are free space.
    """
    empty_places = np.zeros((0, 3), dtype=np.float64)
    empty_edges = np.zeros((0, 2), dtype=np.int32)
    if len(surface) == 0 or len(segments) == 0:
        return empty_places, empty_edges, empty_places

    surface, segments = _clip(surface, segments, bounds)
    if len(surface) == 0 or len(segments) == 0:
        return empty_places, empty_edges, empty_places

    origin, shape = _grid_shape(surface, segments, voxel_m)
    if int(np.prod(shape)) > _MAX_VOXELS:
        raise ValueError(f"place grid {shape} exceeds {_MAX_VOXELS} voxels")

    occupied = np.zeros(shape, dtype=bool)
    _scatter(occupied, surface, origin, voxel_m)
    occupied = binary_dilation(occupied, structure=_DILATION)
    free = np.zeros(shape, dtype=bool)
    _scatter_segments(free, segments, origin, voxel_m)
    free = binary_dilation(free, structure=_DILATION)
    free &= ~occupied
    if not occupied.any() or not free.any():
        return empty_places, empty_edges, empty_places

    dist_vox, parent = distance_transform_edt(~occupied, return_indices=True)
    dist_m = dist_vox * float(voxel_m)
    on_skeleton = _between_two_surfaces(parent, shape) & free & (dist_m >= clearance_m)
    if not on_skeleton.any():
        return empty_places, empty_edges, empty_places

    positions = _centers(on_skeleton, origin, voxel_m)
    kept = _thin(positions, dist_m[on_skeleton], merge_m)
    positions = positions[kept]
    distance_to_camera = np.linalg.norm(positions - camera, axis=1)
    active = positions[distance_to_camera <= window_radius_m]
    archived = positions[distance_to_camera > window_radius_m]
    active, edges = _connect(active, on_skeleton, free, dist_m, origin, voxel_m, clearance_m)
    return active, edges, archived


def _clip(
    surface: NDArray[np.float64],
    segments: NDArray[np.float64],
    bounds: tuple[NDArray[np.float64], NDArray[np.float64]] | None,
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    if bounds is None:
        return surface, segments
    low, high = bounds
    keep_surface = np.all((surface >= low) & (surface <= high), axis=1)
    midpoint = segments.mean(axis=1)
    keep_segment = np.all((midpoint >= low) & (midpoint <= high), axis=1)
    return surface[keep_surface], segments[keep_segment]


def _grid_shape(
    surface: NDArray[np.float64],
    segments: NDArray[np.float64],
    voxel_m: float,
) -> tuple[NDArray[np.float64], tuple[int, int, int]]:
    points = np.vstack((surface, segments.reshape(-1, 3)))
    origin = points.min(axis=0) - voxel_m
    high = points.max(axis=0) + voxel_m
    shape = np.maximum(np.ceil((high - origin) / voxel_m).astype(int), 1)
    return origin, (int(shape[0]), int(shape[1]), int(shape[2]))


def _scatter(
    grid: NDArray[np.bool_],
    points: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
) -> None:
    index = np.floor((points - origin) / voxel_m).astype(np.int32)
    shape = np.array(grid.shape)
    inside = np.all((index >= 0) & (index < shape), axis=1)
    index = index[inside]
    if len(index) == 0:
        return
    grid[index[:, 0], index[:, 1], index[:, 2]] = True


def _scatter_segments(
    grid: NDArray[np.bool_],
    segments: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
) -> None:
    starts = segments[:, 0]
    ends = segments[:, 1]
    delta = ends - starts
    length = np.linalg.norm(delta, axis=1)
    longest = float(length.max()) if len(length) else 0.0
    if longest <= 0.0:
        _scatter(grid, starts, origin, voxel_m)
        return
    steps = np.arange(0.0, longest + voxel_m, voxel_m)
    shape = np.array(grid.shape)
    for begin in range(0, len(segments), 4096):
        stop = begin + 4096
        piece_delta = delta[begin:stop]
        piece_length = length[begin:stop]
        piece_start = starts[begin:stop]
        scale = steps[None, :] / np.maximum(piece_length[:, None], 1e-9)
        live = steps[None, :] <= piece_length[:, None]
        points = piece_start[:, None, :] + piece_delta[:, None, :] * scale[:, :, None]
        index = np.floor((points - origin) / voxel_m).astype(np.int32)
        inside = live & np.all((index >= 0) & (index < shape), axis=2)
        chosen = index[inside]
        if len(chosen) == 0:
            continue
        grid[chosen[:, 0], chosen[:, 1], chosen[:, 2]] = True


def _between_two_surfaces(
    parent: NDArray[np.intp], shape: tuple[int, int, int]
) -> NDArray[np.bool_]:
    """True where a voxel lies between two facing surfaces.

    The directions from the voxel to those surfaces must meet at more than
    a right angle (see ``_MIN_PARENT_COS``). A voxel in front of one wall,
    or in a corner, fails this and is not a place.
    """
    voxel = np.indices(shape)
    to_own = parent.astype(np.float64) - voxel
    own_length = np.linalg.norm(to_own, axis=0)
    between = np.zeros(shape, dtype=bool)
    for axis in range(3):
        for direction in (-1, 1):
            neighbor = _shift_parent(parent, axis, direction).astype(np.float64)
            to_neighbor = neighbor - voxel
            different = np.sum((neighbor - parent) ** 2, axis=0) > 0.5
            length = own_length * np.linalg.norm(to_neighbor, axis=0)
            cosine = np.sum(to_own * to_neighbor, axis=0) / np.maximum(length, 1e-6)
            between |= different & (cosine < _MIN_PARENT_COS)
    return between


def _shift_parent(parent: NDArray[np.intp], axis: int, direction: int) -> NDArray[np.intp]:
    """Neighbor parent indices. The face that has no neighbor keeps its own."""
    shifted = parent.copy()
    spatial = axis + 1
    source = [slice(None)] * 4
    dest = [slice(None)] * 4
    if direction > 0:
        source[spatial] = slice(None, -1)
        dest[spatial] = slice(1, None)
    else:
        source[spatial] = slice(1, None)
        dest[spatial] = slice(None, -1)
    shifted[tuple(dest)] = parent[tuple(source)]
    return shifted


def _centers(
    mask: NDArray[np.bool_],
    origin: NDArray[np.float64],
    voxel_m: float,
) -> NDArray[np.float64]:
    index = np.argwhere(mask).astype(np.float64)
    return origin + (index + 0.5) * voxel_m


def _thin(
    positions: NDArray[np.float64],
    distance_m: NDArray[np.float64],
    merge_m: float,
) -> NDArray[np.int64]:
    """Keep the most open skeleton voxels, at least ``merge_m`` apart."""
    order = np.argsort(-distance_m)
    kept: list[int] = []
    kept_positions: list[NDArray[np.float64]] = []
    for index in order:
        point = positions[int(index)]
        if kept_positions:
            stacked = np.stack(kept_positions)
            if np.any(np.linalg.norm(point - stacked, axis=1) < merge_m):
                continue
        kept.append(int(index))
        kept_positions.append(point)
    return np.asarray(kept, dtype=np.int64)


def _connect(
    places: NDArray[np.float64],
    skeleton: NDArray[np.bool_],
    free: NDArray[np.bool_],
    dist_m: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
    clearance_m: float,
) -> tuple[NDArray[np.float64], NDArray[np.int32]]:
    """Connect places along the skeleton.

    Flood-fill labels each skeleton voxel with the nearest place. Places
    whose regions touch get an edge. A straight edge that bends off the
    skeleton is split at the farthest skeleton voxel. Separate pieces are
    joined when a straight walk between them stays in free space. A place
    that still has no edge is removed.
    """
    empty_edges = np.zeros((0, 2), dtype=np.int32)
    if len(places) == 0:
        return places, empty_edges
    nodes = [places[index].copy() for index in range(len(places))]
    edges = _touching(nodes, skeleton, origin, voxel_m) if len(nodes) >= 2 else set()
    skel_dist, skel_parent = distance_transform_edt(~skeleton, return_indices=True)
    for _ in range(_SPLIT_PASSES):
        edges, grew = _split(
            edges,
            nodes,
            skel_dist,
            skel_parent,
            free,
            dist_m,
            origin,
            voxel_m,
            clearance_m,
        )
        if not grew:
            break
    if len(nodes) >= 2:
        _bridge(edges, nodes, free, dist_m, origin, voxel_m, clearance_m)
    nodes, edges = _drop_isolated(nodes, edges)
    if not edges:
        return _as_points(nodes), empty_edges
    return _as_points(nodes), np.asarray(sorted(edges), dtype=np.int32)


def _touching(
    nodes: list[NDArray[np.float64]],
    skeleton: NDArray[np.bool_],
    origin: NDArray[np.float64],
    voxel_m: float,
) -> set[tuple[int, int]]:
    """Places whose skeleton regions share a face, edge, or corner."""
    label = np.full(skeleton.shape, -1, dtype=np.int32)
    wave: deque[tuple[int, int, int]] = deque()
    shape = skeleton.shape
    for index, point in enumerate(nodes):
        ijk = _on_skeleton(point, skeleton, origin, voxel_m)
        if ijk is None or label[ijk] >= 0:
            continue
        label[ijk] = index
        wave.append(ijk)
    found: set[tuple[int, int]] = set()
    while wave:
        x, y, z = wave.popleft()
        here = int(label[x, y, z])
        for dx, dy, dz in _NEIGHBORS:
            nx, ny, nz = x + dx, y + dy, z + dz
            if nx < 0 or ny < 0 or nz < 0 or nx >= shape[0] or ny >= shape[1] or nz >= shape[2]:
                continue
            if not skeleton[nx, ny, nz]:
                continue
            other = int(label[nx, ny, nz])
            if other < 0:
                label[nx, ny, nz] = here
                wave.append((nx, ny, nz))
            elif other != here:
                found.add((here, other) if here < other else (other, here))
    return found


def _on_skeleton(
    point: NDArray[np.float64],
    skeleton: NDArray[np.bool_],
    origin: NDArray[np.float64],
    voxel_m: float,
) -> tuple[int, int, int] | None:
    ijk = np.rint((point - origin) / voxel_m - 0.5).astype(np.int32)
    shape = skeleton.shape
    if np.any(ijk < 0) or np.any(ijk >= np.array(shape)):
        return None
    here = (int(ijk[0]), int(ijk[1]), int(ijk[2]))
    if skeleton[here]:
        return here
    for dx, dy, dz in _NEIGHBORS:
        neighbor = (here[0] + dx, here[1] + dy, here[2] + dz)
        if (
            0 <= neighbor[0] < shape[0]
            and 0 <= neighbor[1] < shape[1]
            and 0 <= neighbor[2] < shape[2]
            and skeleton[neighbor]
        ):
            return neighbor
    return None


def _split(
    edges: set[tuple[int, int]],
    nodes: list[NDArray[np.float64]],
    skel_dist: NDArray[np.float64],
    skel_parent: NDArray[np.intp],
    free: NDArray[np.bool_],
    dist_m: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
    clearance_m: float,
) -> tuple[set[tuple[int, int]], bool]:
    """Insert a place where a straight edge leaves the skeleton."""
    updated = set(edges)
    grew = False
    for start, end in list(edges):
        if (start, end) not in updated:
            continue
        samples = _line_samples(nodes[start], nodes[end], voxel_m)
        index = _line_index(samples, origin, voxel_m, skel_dist.shape)
        if index is None:
            updated.discard((start, end))
            continue
        deviation = skel_dist[index]
        if float(np.max(deviation)) <= _SPLIT_VOXELS and _line_is_free(
            index, free, dist_m, clearance_m
        ):
            continue
        worst = int(np.argmax(deviation))
        parent = skel_parent[:, index[0][worst], index[1][worst], index[2][worst]]
        inserted = origin + (parent.astype(np.float64) + 0.5) * voxel_m
        if _near_existing(inserted, nodes, voxel_m):
            if not _line_is_free(index, free, dist_m, clearance_m):
                updated.discard((start, end))
            continue
        new_index = len(nodes)
        nodes.append(inserted)
        updated.discard((start, end))
        updated.add((start, new_index) if start < new_index else (new_index, start))
        updated.add((end, new_index) if end < new_index else (new_index, end))
        grew = True
    return updated, grew


def _line_samples(
    start: NDArray[np.float64], end: NDArray[np.float64], voxel_m: float
) -> NDArray[np.float64]:
    length = float(np.linalg.norm(end - start))
    count = max(int(np.ceil(length / voxel_m)), 1)
    weights = np.linspace(0.0, 1.0, count + 1)
    return start + (end - start) * weights[:, None]


def _line_index(
    samples: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
    shape: tuple[int, int, int],
) -> tuple[NDArray[np.int32], NDArray[np.int32], NDArray[np.int32]] | None:
    index = np.floor((samples - origin) / voxel_m).astype(np.int32)
    bounds = np.array(shape)
    if np.any((index < 0) | (index >= bounds)):
        return None
    return index[:, 0], index[:, 1], index[:, 2]


def _line_is_free(
    index: tuple[NDArray[np.int32], NDArray[np.int32], NDArray[np.int32]],
    free: NDArray[np.bool_],
    dist_m: NDArray[np.float64],
    clearance_m: float,
) -> bool:
    return bool(np.all(free[index]) and np.all(dist_m[index] >= clearance_m))


def _near_existing(
    point: NDArray[np.float64], nodes: list[NDArray[np.float64]], merge_m: float
) -> bool:
    stacked = np.stack(nodes)
    return bool(np.any(np.linalg.norm(point - stacked, axis=1) < merge_m))


def _drop_isolated(
    nodes: list[NDArray[np.float64]],
    edges: set[tuple[int, int]],
) -> tuple[list[NDArray[np.float64]], set[tuple[int, int]]]:
    """Drop places that never received an edge.

    Hydra removes those after it has tried to connect the window. A place
    whose straight walk to every other place hits a surface is in that set.
    """
    used = {index for edge in edges for index in edge}
    if len(used) == len(nodes):
        return nodes, edges
    order = sorted(used)
    remap = {old: new for new, old in enumerate(order)}
    kept = [nodes[index] for index in order]
    remapped = {
        (remap[start], remap[end]) if remap[start] < remap[end] else (remap[end], remap[start])
        for start, end in edges
    }
    return kept, remapped


def _bridge(
    edges: set[tuple[int, int]],
    nodes: list[NDArray[np.float64]],
    free: NDArray[np.bool_],
    dist_m: NDArray[np.float64],
    origin: NDArray[np.float64],
    voxel_m: float,
    clearance_m: float,
) -> None:
    """Join separate pieces when a straight walk between them stays free."""
    parent = list(range(len(nodes)))

    def find(index: int) -> int:
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for start, end in edges:
        ra, rb = find(start), find(end)
        if ra != rb:
            parent[ra] = rb
    points = np.stack(nodes)
    blocked: set[tuple[int, int]] = set()
    for _ in range(len(nodes) - 1):
        roots = [find(index) for index in range(len(nodes))]
        if len(set(roots)) == 1:
            return
        pairs: list[tuple[float, int, int]] = []
        for start in range(len(nodes)):
            for end in range(start + 1, len(nodes)):
                if roots[start] == roots[end] or (start, end) in blocked:
                    continue
                pairs.append((float(np.linalg.norm(points[start] - points[end])), start, end))
        pairs.sort()
        joined = False
        for _, start, end in pairs:
            samples = _line_samples(points[start], points[end], voxel_m)
            index = _line_index(samples, origin, voxel_m, free.shape)
            if index is None or not _line_is_free(index, free, dist_m, clearance_m):
                blocked.add((start, end))
                continue
            edges.add((start, end))
            parent[find(start)] = find(end)
            joined = True
            break
        if not joined:
            return


def _as_points(nodes: list[NDArray[np.float64]]) -> NDArray[np.float64]:
    if not nodes:
        return np.zeros((0, 3), dtype=np.float64)
    return np.stack(nodes)
