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

"""Active-window surface, free space, and places for one synced walk.

The window reads Sync and fuses its own depth. Color is sampled onto that
depth grid, the same way as the first surface. It does not take the first-stage
mesh. Hydra's example config uses 0.1 m voxels and a 0.3 m truncation band.
This stage uses 2 cm voxels so the surface matches the checked 2 cm mesh, and
keeps that mesh's band of 4 voxels (8 cm). The window radius stays 8 m.

A block whose center is more than 8 m from the current camera is copied into
the archive and removed. Later frames do not change it. Free space is the
ray in front of a depth hit, stopping one clearance short of the surface.
The clearance is configuration: the papers do not print a body radius.

Places are the free-space skeleton of that window. The distance field says
how far each free voxel is from the surface. A voxel on the skeleton lies
between two surfaces. Those voxels are thinned to a sparse graph: an edge
is a straight line that stays on the skeleton. A place that leaves the 8 m
window is archived and not updated. Cutting the graph into rooms is later.
"""

from __future__ import annotations

from collections.abc import Callable, MutableMapping
from dataclasses import dataclass
import time

import numpy as np
from numpy.typing import NDArray
import open3d as o3d  # type: ignore[import-untyped]

from dimos.mapping.metric.places import ESDF_VOXEL_M, MERGE_PLACE_M, extract_places
from dimos.mapping.metric.surface import DEPTH_TRUNC_M, FIVE_HZ_STRIDE, MIN_DEPTH_M, color_on_depth
from dimos.mapping.metric.sync import SceneSync, SyncedFrame

VOXEL_LENGTH_M = 0.02
WINDOW_RADIUS_M = 8.0
_BLOCK_RESOLUTION = 16
_TRUNC_VOXELS = 4
_WEIGHT_MIN = 0.5
_BLOCK_COUNT = 8000
CLEARANCE_M = 0.3
PLACE_SPACING_M = MERGE_PLACE_M
# Standing room above a place. Used by the headroom check, not by the skeleton.
# The papers do not print this height.
HEADROOM_M = 1.2
Block = tuple[int, int, int]
_RAY_STRIDE = 4
_PACK_BIAS = 100_000
_PACK_STRIDE = 200_003


@dataclass(frozen=True)
class WindowMap:
    """Active surface, archived surface, and the place graph inside the window."""

    active_vertices: NDArray[np.float64]
    active_triangles: NDArray[np.int32]
    active_colors: NDArray[np.float64]
    archived_vertices: NDArray[np.float64]
    archived_triangles: NDArray[np.int32]
    archived_colors: NDArray[np.float64]
    places: NDArray[np.float64]
    edges: NDArray[np.int32]
    archived_places: NDArray[np.float64]
    trajectory: NDArray[np.float64]


def build_window(
    scene: SceneSync,
    *,
    stride: int = FIVE_HZ_STRIDE,
    voxel_length_m: float = VOXEL_LENGTH_M,
    window_radius_m: float = WINDOW_RADIUS_M,
    clearance_m: float = CLEARANCE_M,
    place_spacing_m: float = PLACE_SPACING_M,
    block_count: int = _BLOCK_COUNT,
    max_frames: int = 0,
    progress: Callable[[int, int], None] | None = None,
    after_frame: Callable[[int, int, SyncedFrame, Callable[[], _Mesh]], None] | None = None,
    after_blocks: Callable[
        [
            int,
            int,
            SyncedFrame,
            NDArray[np.uint16],
            set[Block],
            float,
            Callable[[set[Block]], _Mesh],
        ],
        None,
    ]
    | None = None,
    profile: MutableMapping[str, float] | None = None,
    frame_seconds: list[float] | None = None,
    before_frame: Callable[[], None] | None = None,
) -> WindowMap:
    """Fuse ``scene.frames[::stride]`` and keep only the 8 m window active.

    ``after_frame`` runs once the frame is in the map. Its last argument
    returns the active-window mesh fused so far (not the archive).
    ``max_frames`` stops after that many strided frames when positive.
    ``profile`` accumulates wall seconds for fuse / free / archive / places.
    """
    if stride < 1:
        raise ValueError("stride must be at least 1")
    if voxel_length_m <= 0 or window_radius_m <= 0 or clearance_m <= 0 or place_spacing_m <= 0:
        raise ValueError("lengths must be positive")
    if max_frames < 0:
        raise ValueError("max_frames must be non-negative")
    frames = scene.frames[::stride]
    if not frames:
        raise ValueError("no frames to fuse")
    if max_frames > 0:
        frames = frames[:max_frames]

    grid = o3d.t.geometry.VoxelBlockGrid(
        attr_names=("tsdf", "weight", "color"),
        attr_dtypes=(o3d.core.float32, o3d.core.float32, o3d.core.float32),
        attr_channels=((1,), (1,), (3,)),
        voxel_size=float(voxel_length_m),
        block_resolution=_BLOCK_RESOLUTION,
        block_count=int(block_count),
        device=o3d.core.Device("CPU:0"),
    )
    block_size = _BLOCK_RESOLUTION * float(voxel_length_m)
    intrinsic = o3d.core.Tensor(scene.depth_intrinsic[:3, :3], dtype=o3d.core.Dtype.Float64)
    archived: list[_Mesh] = []
    segments: list[NDArray[np.float64]] = []
    trajectory = np.zeros((len(frames), 3), dtype=np.float64)
    depth_max = min(DEPTH_TRUNC_M, float(window_radius_m))

    for index, frame in enumerate(frames):
        if before_frame is not None:
            before_frame()
        frame_started = started = time.perf_counter()
        depth = _depth_millimeters(scene, frame)
        image = o3d.t.geometry.Image(o3d.core.Tensor(depth))
        colored = _color_image(scene, frame, depth)
        extrinsic = o3d.core.Tensor(np.linalg.inv(frame.pose), dtype=o3d.core.Dtype.Float64)
        coords = grid.compute_unique_block_coordinates(
            image, intrinsic, extrinsic, 1000.0, depth_max
        )
        if coords.shape[0] > 0:
            grid.integrate(
                coords,
                image,
                colored,
                intrinsic,
                extrinsic,
                1000.0,
                depth_max,
                float(_TRUNC_VOXELS),
            )
        _add_profile(profile, "fuse_tsdf", started)
        camera = frame.pose[:3, 3]
        started = time.perf_counter()
        archived.extend(_archive_far_blocks(grid, camera, window_radius_m, block_size))
        _add_profile(profile, "archive_blocks", started)
        started = time.perf_counter()
        segments.append(
            _free_segments(
                depth.astype(np.float64) / 1000.0,
                scene.depth_intrinsic,
                frame.pose,
                clearance_m,
            )
        )
        _add_profile(profile, "free_space", started)
        trajectory[index] = camera
        if after_frame is not None:
            after_frame(index, len(frames), frame, lambda: _mesh_arrays(grid))
        if after_blocks is not None:
            touched: set[Block] = {(int(x), int(y), int(z)) for x, y, z in coords.numpy()}
            after_blocks(
                index,
                len(frames),
                frame,
                depth,
                touched,
                block_size,
                lambda blocks: _mesh_blocks(grid, blocks, voxel_length_m),
            )
        if frame_seconds is not None:
            frame_seconds.append(time.perf_counter() - frame_started)
        if progress is not None:
            progress(index + 1, len(frames))

    started = time.perf_counter()
    active_vertices, active_triangles, active_colors = _mesh_arrays(grid)
    archived_vertices, archived_triangles, archived_colors = _join_meshes(archived)
    _add_profile(profile, "final_mesh", started)
    margin = np.full(3, window_radius_m)
    started = time.perf_counter()
    try:
        places, edges, archived_places = extract_places(
            _join_points([active_vertices, archived_vertices]),
            _join_segments(segments),
            trajectory[-1],
            voxel_m=ESDF_VOXEL_M,
            clearance_m=clearance_m,
            window_radius_m=window_radius_m,
            merge_m=place_spacing_m,
            bounds=(trajectory.min(axis=0) - margin, trajectory.max(axis=0) + margin),
        )
    except ValueError as exc:
        _add_profile(profile, "places", started)
        if "place grid" not in str(exc):
            raise
        # Large outdoor walks can exceed the ESDF voxel budget; keep the map.
        print(f"places skipped: {exc}", flush=True)
        places = np.zeros((0, 3), dtype=np.float64)
        edges = np.zeros((0, 2), dtype=np.int32)
        archived_places = np.zeros((0, 3), dtype=np.float64)
    else:
        _add_profile(profile, "places", started)
    return WindowMap(
        active_vertices=active_vertices,
        active_triangles=active_triangles,
        active_colors=active_colors,
        archived_vertices=archived_vertices,
        archived_triangles=archived_triangles,
        archived_colors=archived_colors,
        places=places,
        edges=edges,
        archived_places=archived_places,
        trajectory=trajectory,
    )


def _add_profile(profile: MutableMapping[str, float] | None, name: str, started: float) -> None:
    if profile is None:
        return
    profile[name] = profile.get(name, 0.0) + (time.perf_counter() - started)


def _depth_millimeters(scene: SceneSync, frame: SyncedFrame) -> NDArray[np.uint16]:
    depth = np.array(scene.depth(frame).data, dtype=np.uint16, copy=True)
    meters = depth.astype(np.float32) / 1000.0
    depth[(meters < MIN_DEPTH_M) | (meters > DEPTH_TRUNC_M)] = 0
    return np.ascontiguousarray(depth)


def _color_image(
    scene: SceneSync, frame: SyncedFrame, depth_mm: NDArray[np.uint16]
) -> o3d.t.geometry.Image:
    rgb = color_on_depth(
        scene.color(frame).data,
        depth_mm.astype(np.float32) / 1000.0,
        scene.depth_intrinsic,
        scene.color_intrinsic,
        scene.depth_extrinsic,
        scene.color_extrinsic,
    )
    return o3d.t.geometry.Image(o3d.core.Tensor(np.ascontiguousarray(rgb)))


def _active_keys(grid: o3d.t.geometry.VoxelBlockGrid) -> NDArray[np.int32]:
    mapping = grid.hashmap()
    if mapping.size() == 0:
        return np.zeros((0, 3), dtype=np.int32)
    indices = mapping.active_buf_indices().numpy()
    return np.asarray(mapping.key_tensor().numpy()[indices], dtype=np.int32)


def _archive_far_blocks(
    grid: o3d.t.geometry.VoxelBlockGrid,
    camera: NDArray[np.float64],
    radius: float,
    block_size: float,
) -> list[_Mesh]:
    keys = _active_keys(grid)
    if len(keys) == 0:
        return []
    centers = (keys.astype(np.float64) + 0.5) * block_size
    far = np.linalg.norm(centers - camera, axis=1) > radius
    if not np.any(far):
        return []
    outgoing: set[Block] = {(int(x), int(y), int(z)) for x, y, z in keys[far]}
    vertices, triangles, colors = _mesh_blocks(
        grid, block_neighbors(outgoing), block_size / _BLOCK_RESOLUTION
    )
    piece = _clip(vertices, triangles, colors, keys[far], block_size)
    grid.hashmap().erase(o3d.core.Tensor(np.ascontiguousarray(keys[far])))
    return [piece]


def block_neighbors(blocks: set[Block]) -> set[Block]:
    """Include the one-block halo needed to mesh across TSDF block boundaries."""
    return {
        (x + dx, y + dy, z + dz)
        for x, y, z in blocks
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        for dz in (-1, 0, 1)
    }


def block_mask(
    points: NDArray[np.float64], blocks: set[Block], block_size: float
) -> NDArray[np.bool_]:
    keys = np.floor(points / block_size).astype(np.int32)
    return _membership(
        _pack(keys), _pack(np.asarray(sorted(blocks), dtype=np.int32).reshape(-1, 3))
    )


def _mesh_blocks(grid: o3d.t.geometry.VoxelBlockGrid, blocks: set[Block], voxel_m: float) -> _Mesh:
    if not blocks:
        return _empty_mesh()
    keys = o3d.core.Tensor(np.asarray(sorted(blocks), dtype=np.int32))
    source_ids, present = grid.hashmap().find(keys)
    rows = np.flatnonzero(present.numpy())
    if len(rows) == 0:
        return _empty_mesh()
    names = ("tsdf", "weight", "color")
    local = o3d.t.geometry.VoxelBlockGrid(
        attr_names=names,
        attr_dtypes=(o3d.core.float32,) * 3,
        attr_channels=((1,), (1,), (3,)),
        voxel_size=voxel_m,
        block_resolution=_BLOCK_RESOLUTION,
        block_count=len(rows),
    )
    destination_ids, _ = local.hashmap().activate(keys[rows])
    for name in names:
        local.attribute(name)[destination_ids.to(o3d.core.int64)] = grid.attribute(name)[
            source_ids[rows].to(o3d.core.int64)
        ]
    return _mesh_arrays(local)


def _mesh_arrays(grid: o3d.t.geometry.VoxelBlockGrid) -> _Mesh:
    if grid.hashmap().size() == 0:
        return _empty_mesh()
    mesh = grid.extract_triangle_mesh(weight_threshold=_WEIGHT_MIN)
    vertices = np.asarray(mesh.vertex.positions.numpy(), dtype=np.float64)
    triangles = np.asarray(mesh.triangle.indices.numpy(), dtype=np.int32)
    if vertices.size == 0:
        return _empty_mesh()
    colors = np.asarray(mesh.vertex.colors.numpy(), dtype=np.float64)
    vertices = vertices.reshape(-1, 3)
    if colors.shape != (len(vertices), 3):
        raise RuntimeError("fused mesh has no vertex color")
    return vertices, triangles.reshape(-1, 3), colors.reshape(-1, 3)


def _clip(
    vertices: NDArray[np.float64],
    triangles: NDArray[np.int32],
    colors: NDArray[np.float64],
    far_keys: NDArray[np.int32],
    block_size: float,
) -> _Mesh:
    if len(vertices) == 0 or len(triangles) == 0:
        return _empty_mesh()
    vertex_keys = np.floor(vertices / block_size).astype(np.int32)
    archived = _membership(_pack(vertex_keys), _pack(far_keys))
    keep = archived[triangles].all(axis=1)
    kept = triangles[keep]
    if len(kept) == 0:
        return _empty_mesh()
    used = np.unique(kept)
    remap = np.full(len(vertices), -1, dtype=np.int32)
    remap[used] = np.arange(len(used), dtype=np.int32)
    return vertices[used], remap[kept], colors[used]


def _pack(keys: NDArray[np.int32]) -> NDArray[np.int64]:
    shifted = keys.astype(np.int64) + _PACK_BIAS
    return (shifted[:, 0] * _PACK_STRIDE + shifted[:, 1]) * _PACK_STRIDE + shifted[:, 2]


def _membership(values: NDArray[np.int64], pool: NDArray[np.int64]) -> NDArray[np.bool_]:
    order = np.argsort(pool)
    pool = pool[order]
    found = np.searchsorted(pool, values)
    found = np.clip(found, 0, max(len(pool) - 1, 0))
    if len(pool) == 0:
        return np.zeros(len(values), dtype=bool)
    return pool[found] == values


def _free_segments(
    depth_m: NDArray[np.float64],
    intrinsic: NDArray[np.float64],
    pose: NDArray[np.float64],
    clearance_m: float,
) -> NDArray[np.float64]:
    """Rays from the camera to one clearance before each depth hit."""
    sampled = depth_m[::_RAY_STRIDE, ::_RAY_STRIDE]
    height, width = sampled.shape
    vs, us = np.indices((height, width))
    us = us * _RAY_STRIDE
    vs = vs * _RAY_STRIDE
    valid = sampled > clearance_m * 2.0
    if not np.any(valid):
        return np.zeros((0, 2, 3), dtype=np.float64)
    fx, fy = float(intrinsic[0, 0]), float(intrinsic[1, 1])
    cx, cy = float(intrinsic[0, 2]), float(intrinsic[1, 2])
    z = sampled[valid]
    points_cam = np.stack(((us[valid] - cx) * z / fx, (vs[valid] - cy) * z / fy, z), axis=1)
    rotation = pose[:3, :3]
    origin = pose[:3, 3]
    points = points_cam @ rotation.T + origin
    rays = points - origin
    length = np.linalg.norm(rays, axis=1)
    scale = (length - clearance_m) / length
    ends = origin + rays * scale[:, None]
    starts = np.broadcast_to(origin, ends.shape).copy()
    return np.stack((starts, ends), axis=1)


def _join_segments(parts: list[NDArray[np.float64]]) -> NDArray[np.float64]:
    kept = [part for part in parts if len(part)]
    if not kept:
        return np.zeros((0, 2, 3), dtype=np.float64)
    return np.concatenate(kept, axis=0)


def _drop_unwalkable(
    vertices: NDArray[np.float64],
    triangles: NDArray[np.int32],
    places: NDArray[np.float64],
    edges: NDArray[np.int32],
    headroom_m: float = HEADROOM_M,
) -> tuple[NDArray[np.float64], NDArray[np.int32]]:
    """Remove places and edges that pass under a nearby surface."""
    empty_edges = np.zeros((0, 2), dtype=np.int32)
    if len(places) == 0 or len(triangles) == 0:
        return places, edges
    scene = _ray_scene(vertices, triangles)
    standing = _headroom(scene, places, headroom_m)
    remap = np.full(len(places), -1, dtype=np.int32)
    remap[standing] = np.arange(int(np.sum(standing)), dtype=np.int32)
    places = places[standing]
    if len(edges) == 0 or len(places) == 0:
        return places, empty_edges
    surviving = standing[edges].all(axis=1)
    if not np.any(surviving):
        return places, empty_edges
    kept_idx = edges[surviving]
    kept = np.stack((remap[kept_idx[:, 0]], remap[kept_idx[:, 1]]), axis=1)
    open_edge = np.ones(len(kept), dtype=bool)
    for index, (start, end) in enumerate(kept):
        samples = _segment_samples(places[int(start)], places[int(end)])
        if not np.all(_headroom(scene, samples, headroom_m)):
            open_edge[index] = False
    return places, kept[open_edge]


def _ray_scene(
    vertices: NDArray[np.float64], triangles: NDArray[np.int32]
) -> o3d.t.geometry.RaycastingScene:
    mesh = o3d.geometry.TriangleMesh(
        o3d.utility.Vector3dVector(vertices),
        o3d.utility.Vector3iVector(triangles),
    )
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return scene


def _headroom(
    scene: o3d.t.geometry.RaycastingScene,
    points: NDArray[np.float64],
    headroom_m: float,
) -> NDArray[np.bool_]:
    """True when the upward ray stays clear for ``headroom_m``."""
    origins = np.array(points, dtype=np.float32, copy=True)
    origins[:, 2] += 0.05
    directions = np.zeros_like(origins)
    directions[:, 2] = 1.0
    rays = o3d.core.Tensor(np.hstack((origins, directions)))
    distance = scene.cast_rays(rays)["t_hit"].numpy()
    missed = ~np.isfinite(distance)
    return missed | (distance >= headroom_m)


def _segment_samples(start: NDArray[np.float64], end: NDArray[np.float64]) -> NDArray[np.float64]:
    length = float(np.linalg.norm(end - start))
    count = max(int(np.ceil(length / 0.1)), 1)
    weights = np.linspace(0.0, 1.0, count + 1)
    return start + (end - start) * weights[:, None]


def _join_points(parts: list[NDArray[np.float64]]) -> NDArray[np.float64]:
    kept = [part for part in parts if len(part)]
    if not kept:
        return np.zeros((0, 3), dtype=np.float64)
    return np.vstack(kept)


def _current_mesh(grid: o3d.t.geometry.VoxelBlockGrid, archived: list[_Mesh]) -> _Mesh:
    return _join_meshes([_mesh_arrays(grid), _join_meshes(archived)])


def _join_meshes(parts: list[_Mesh]) -> _Mesh:
    vertices: list[NDArray[np.float64]] = []
    triangles: list[NDArray[np.int32]] = []
    colors: list[NDArray[np.float64]] = []
    offset = 0
    for piece_vertices, piece_triangles, piece_colors in parts:
        if len(piece_vertices) == 0 or len(piece_triangles) == 0:
            continue
        vertices.append(piece_vertices)
        triangles.append(piece_triangles + offset)
        colors.append(piece_colors)
        offset += len(piece_vertices)
    if not vertices:
        return _empty_mesh()
    return np.vstack(vertices), np.vstack(triangles), np.vstack(colors)


def _empty_mesh() -> _Mesh:
    return (
        np.zeros((0, 3), dtype=np.float64),
        np.zeros((0, 3), dtype=np.int32),
        np.zeros((0, 3), dtype=np.float64),
    )


_Mesh = tuple[NDArray[np.float64], NDArray[np.int32], NDArray[np.float64]]
