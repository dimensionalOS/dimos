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

"""Replay a metric map with periodic, background segmentation of touched blocks.

The worker receives a local mesh with neighboring context. Only labels in
the touched blocks are applied, using the context to match old object IDs.
Frames keep updating the TSDF and observation index while the worker runs.
"""

from __future__ import annotations

import argparse
from collections import deque
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from functools import partial
import os
from pathlib import Path
import subprocess
from threading import Timer
import time
from typing import Self

import numpy as np
from numpy.typing import NDArray

from dimos.mapping.metric.deform import DeformationGraph, build_deformation_graph
from dimos.mapping.metric.demo_fuse_surface import write_surface, write_viewer
from dimos.mapping.metric.fragments import (
    OVERLAP_VOXEL_M,
    PERSISTENT_OBSERVATIONS,
    DepthIndex,
    Fragment,
    LocalObjectFront,
    ObjectFront,
    ObjectTrack,
    _voxel_counts,
    paint_mesh,
    unproject_depth,
)
from dimos.mapping.metric.surface import FIVE_HZ_STRIDE, FusedSurface
from dimos.mapping.metric.sync import SceneSync, SyncedFrame
from dimos.mapping.metric.window import (
    Block,
    WindowMap,
    _Mesh,
    block_mask,
    block_neighbors,
    build_window,
)

# Sensor frames between surface cuts. Fifty frames at 5 Hz is ten seconds.
RESEGMENT_EVERY = 50
CONTEXT_FRAMES = 100
_Labels = tuple[NDArray[np.int64], NDArray[np.int64]]

SCANNET_CLASSES = (
    "wall",
    "floor",
    "cabinet",
    "bed",
    "chair",
    "sofa",
    "table",
    "door",
    "window",
    "bookshelf",
    "picture",
    "counter",
    "desk",
    "curtain",
    "refrigerator",
    "showercurtrain",
    "toilet",
    "sink",
    "bathtub",
    "otherfurniture",
)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--resegment-every", type=int, default=RESEGMENT_EVERY)
    parser.add_argument("--context-frames", type=int, default=CONTEXT_FRAMES)
    parser.add_argument("--segment-timeout", type=float, default=20.0)
    parser.add_argument(
        "--pace-hz", type=float, default=0.0, help="Pace replay; zero runs uncapped"
    )
    parser.add_argument("--oneformer-python", type=Path, default=_env_path("ONEFORMER_PYTHON"))
    parser.add_argument("--oneformer-script", type=Path, default=_env_path("ONEFORMER_SCRIPT"))
    args = parser.parse_args()
    if not 1 <= args.resegment_every <= args.context_frames or not args.segment_timeout > 0:
        parser.error("require 1 <= resegment interval <= context frames and positive timeout")
    if not args.pace_hz >= 0:
        parser.error("require nonnegative pace")
    if args.max_frames < 0:
        parser.error("require nonnegative max frames")
    if args.oneformer_python is None or args.oneformer_script is None:
        raise FileNotFoundError("set ONEFORMER_PYTHON and ONEFORMER_SCRIPT")

    def _report(done: int, total: int) -> None:
        if done == total or done % 20 == 0:
            print(f"window {done}/{total}", flush=True)

    args.output.mkdir(parents=True, exist_ok=True)
    profile: dict[str, float] = {}
    frame_seconds: list[float] = []
    front = LocalObjectFront()
    try:
        print("opening recording and starting OneFormer", flush=True)
        frame_limit = (args.max_frames - 1) * FIVE_HZ_STRIDE + 1 if args.max_frames else 0
        with (
            SceneSync(args.scene, frame_limit=frame_limit) as scene,
            _OneFormer(args.oneformer_python, args.oneformer_script) as segmenter,
            ThreadPoolExecutor(max_workers=1) as executor,
        ):
            print("recording and worker ready", flush=True)
            index = DepthIndex()
            recent: deque[set[Block]] = deque(maxlen=args.context_frames)
            dirty: set[Block] = set()
            pending: (
                tuple[
                    Future[tuple[_Labels, float]],
                    NDArray[np.float64],
                    set[Block],
                    float,
                    int,
                    float,
                ]
                | None
            ) = None
            last_patch: Callable[[], None] | None = None
            replay_start: float | None = None

            def apply_result(*, wait: bool = False) -> None:
                nonlocal pending
                if pending is None:
                    return
                future, vertices, core, block_size, frame_id, submitted = pending
                if not wait and not future.done():
                    return
                (instances, semantic), model_seconds = future.result()
                profile["oneformer"] = profile.get("oneformer", 0.0) + model_seconds
                started = time.perf_counter()
                changed = front.retarget_patch(
                    vertices,
                    instances,
                    semantic,
                    partial(block_mask, blocks=core, block_size=block_size),
                )
                retarget_seconds = time.perf_counter() - started
                _bump(profile, "retarget", started)
                started = time.perf_counter()
                front.refresh(index, changed)
                _bump(profile, "refresh", started)
                pending = None
                print(
                    f"applied frame {frame_id} changed {len(changed)} "
                    f"match {retarget_seconds:.2f}s latency {time.perf_counter() - submitted:.2f}s",
                    flush=True,
                )

            def submit_patch(
                frame_id: int, block_size: float, mesh: Callable[[set[Block]], _Mesh]
            ) -> None:
                nonlocal pending, dirty
                if not dirty:
                    return
                core = dirty
                dirty = set()
                boundary = block_neighbors(core)
                observed = set().union(*recent)
                context = boundary | (block_neighbors(boundary) & observed)
                started = time.perf_counter()
                vertices, triangles, colors = mesh(block_neighbors(context))
                _bump(profile, "cut_mesh_extract", started)
                # The outer halo supports meshing but is not semantic model input.
                inside = block_mask(vertices, context, block_size)
                triangles = triangles[inside[triangles].all(axis=1)]
                if not len(triangles):
                    return
                used = np.unique(triangles)
                remap = np.zeros(len(vertices), dtype=np.int32)
                remap[used] = np.arange(len(used), dtype=np.int32)
                vertices, triangles, colors = vertices[used], remap[triangles], colors[used]
                stem = args.output / "_cut" / f"{frame_id:06d}"

                def segment() -> tuple[_Labels, float]:
                    begin = time.perf_counter()
                    result = segmenter.segment(
                        vertices, triangles, colors, stem, args.segment_timeout
                    )
                    elapsed = time.perf_counter() - begin
                    print(f"oneformer frame {frame_id} {elapsed:.2f}s", flush=True)
                    return result, elapsed

                print(
                    f"submit frame {frame_id} dirty {len(core)} context {len(context)} "
                    f"vertices {len(vertices)} snapshot {time.perf_counter() - started:.2f}s",
                    flush=True,
                )
                pending = (executor.submit(segment), vertices, core, block_size, frame_id, started)

            def _after(
                index_i: int,
                total: int,
                frame: SyncedFrame,
                depth_mm: NDArray[np.uint16],
                touched: set[Block],
                block_size: float,
                mesh: Callable[[set[Block]], _Mesh],
            ) -> None:
                nonlocal last_patch
                apply_result()
                recent.append(touched)
                dirty.update(touched)
                started = time.perf_counter()
                depth = depth_mm.astype(np.float32) / 1000.0
                points = unproject_depth(
                    depth, scene.depth_intrinsic, frame.pose, scene.depth_extrinsic
                )
                _bump(profile, "unproject", started)
                started = time.perf_counter()
                keys, counts = _voxel_counts(points, OVERLAP_VOXEL_M)
                index.add_voxels(keys, counts, frame.pose, frame.index)
                _bump(profile, "depth_index", started)
                started = time.perf_counter()
                front.observe_voxels(keys, counts, frame.pose, frame.index)
                _bump(profile, "observe", started)
                final = index_i + 1 == total
                if final:
                    last_patch = partial(submit_patch, frame.index, block_size, mesh)
                if final or (index_i + 1) % args.resegment_every == 0:
                    if pending is None:
                        submit_patch(frame.index, block_size, mesh)
                    else:
                        print(f"coalesced frame {frame.index}: worker busy", flush=True)

            def pace() -> None:
                nonlocal replay_start
                if not args.pace_hz:
                    return
                now = time.perf_counter()
                if replay_start is None:
                    replay_start = now
                else:
                    remaining = replay_start + len(frame_seconds) / args.pace_hz - now
                    if remaining > 0:
                        time.sleep(remaining)

            window = build_window(
                scene,
                max_frames=args.max_frames,
                progress=_report,
                after_blocks=_after,
                profile=profile,
                frame_seconds=frame_seconds,
                before_frame=pace,
            )
            apply_result(wait=True)
            if last_patch is not None:
                last_patch()
                apply_result(wait=True)
        started = time.perf_counter()
        _write(window, front, args.output, args.scene.stem)
        _bump(profile, "write", started)
    finally:
        _print_profile(profile)
        if frame_seconds:
            p50, p95 = np.percentile(frame_seconds, [50, 95]) * 1000
            late = sum(elapsed > 0.2 for elapsed in frame_seconds)
            print(
                f"foreground {len(frame_seconds)} frames p50 {p50:.1f}ms p95 {p95:.1f}ms "
                f"max {max(frame_seconds) * 1000:.1f}ms over_200ms {late} "
                f"capacity {len(frame_seconds) / sum(frame_seconds):.2f}Hz",
                flush=True,
            )


def _write(window: WindowMap, front: ObjectFront, output: Path, stem: str) -> None:
    surface = _surface(window)
    promoted = sorted(
        (
            track
            for track in front.tracks
            if track.active and track.obs_count >= PERSISTENT_OBSERVATIONS
        ),
        key=lambda track: track.persistent_id if track.persistent_id >= 0 else track.first_frame,
    )
    fragments = [
        Fragment(track.points, np.zeros(0, dtype=np.float64), 0, track.obs_count, -1)
        for track in promoted
    ]
    colors, painted = paint_mesh(surface.vertices, fragments)
    write_surface(surface, output, "window")
    write_viewer(
        surface,
        output / "viewer.html",
        f"{stem} persistent",
        places=window.places,
        place_edges=window.edges,
        fragment_colors=colors,
        fragment_on=painted,
        fragment_count=len(promoted),
    )
    _write_tracks(output, front)
    graph = _deformation_graph(promoted)
    _write_deform(output, graph)
    counts = [track.obs_count for track in promoted]
    pending = sum(track.persistent_id < 0 for track in front.tracks)
    last_links = sum(edge.kind == "last" for edge in graph.edges)
    print(
        "promoted",
        len(promoted),
        "pending",
        pending,
        "painted",
        int(np.count_nonzero(painted)),
        "obs",
        counts,
        flush=True,
    )
    print(
        "deform objects",
        len(graph.objects),
        "poses",
        len(graph.poses),
        "first",
        len(graph.edges) - last_links,
        "last",
        last_links,
        flush=True,
    )
    for name in SCANNET_CLASSES:
        index = SCANNET_CLASSES.index(name)
        chosen = [track for track in promoted if track.semantic == index]
        if chosen:
            print(f"  {name} {len(chosen)}", flush=True)
    print(output / "viewer.html", flush=True)


def _surface(window: WindowMap) -> FusedSurface:
    vertices = window.active_vertices
    triangles = window.active_triangles
    colors = window.active_colors
    if len(window.archived_vertices) and len(window.archived_triangles):
        offset = len(vertices)
        vertices = np.vstack((vertices, window.archived_vertices))
        triangles = np.vstack((triangles, window.archived_triangles + offset))
        colors = np.vstack((colors, window.archived_colors))
    return FusedSurface(vertices, triangles, window.trajectory, colors)


def _deformation_graph(promoted: list[ObjectTrack]) -> DeformationGraph:
    next_id = 0
    for track in promoted:
        if track.persistent_id >= next_id:
            next_id = track.persistent_id + 1
    items = []
    for track in promoted:
        object_id = track.persistent_id
        if object_id < 0:
            object_id = next_id
            next_id += 1
            track.persistent_id = object_id
        items.append(
            (
                object_id,
                track.points.mean(axis=0),
                track.first_pose,
                track.first_frame,
                track.last_pose,
                track.last_frame,
            )
        )
    return build_deformation_graph(items)


def _write_deform(output: Path, graph: DeformationGraph) -> None:
    if not graph.objects:
        np.savez(
            output / "deform.npz",
            object_id=np.zeros(0, dtype=np.int32),
            centroid=np.zeros((0, 3)),
            pose_frame=np.zeros(0, dtype=np.int32),
            pose=np.zeros((0, 4, 4)),
            edge_object=np.zeros(0, dtype=np.int32),
            edge_frame=np.zeros(0, dtype=np.int32),
            edge_weight=np.zeros(0, dtype=np.float64),
            edge_kind=np.zeros(0, dtype=np.int8),
        )
        return
    object_ids = np.array(sorted(graph.objects), dtype=np.int32)
    pose_frames = np.array(sorted(graph.poses), dtype=np.int32)
    kind = np.array([0 if edge.kind == "first" else 1 for edge in graph.edges], dtype=np.int8)
    np.savez(
        output / "deform.npz",
        object_id=object_ids,
        centroid=np.stack([graph.objects[object_id] for object_id in object_ids]),
        pose_frame=pose_frames,
        pose=np.stack([graph.poses[frame] for frame in pose_frames]),
        edge_object=np.array([edge.object_id for edge in graph.edges], dtype=np.int32),
        edge_frame=np.array([edge.frame for edge in graph.edges], dtype=np.int32),
        edge_weight=np.array([edge.weight for edge in graph.edges], dtype=np.float64),
        edge_kind=kind,
    )


def _write_tracks(output: Path, front: ObjectFront) -> None:
    tracks = front.tracks
    if not tracks:
        np.savez(
            output / "tracks.npz",
            points=np.zeros((0, 3)),
            splits=np.zeros(0, dtype=np.int32),
            obs=np.zeros(0, dtype=np.int32),
            persistent_id=np.zeros(0, dtype=np.int32),
            first_frame=np.zeros(0, dtype=np.int32),
            first_pose=np.zeros((0, 4, 4)),
            last_frame=np.zeros(0, dtype=np.int32),
            last_pose=np.zeros((0, 4, 4)),
            semantic=np.zeros(0, dtype=np.int16),
        )
        return
    np.savez(
        output / "tracks.npz",
        points=np.concatenate([track.points for track in tracks]),
        splits=np.array([len(track.points) for track in tracks], dtype=np.int32),
        obs=np.array([track.obs_count for track in tracks], dtype=np.int32),
        persistent_id=np.array([track.persistent_id for track in tracks], dtype=np.int32),
        first_frame=np.array([track.first_frame for track in tracks], dtype=np.int32),
        first_pose=np.stack([track.first_pose for track in tracks]),
        last_frame=np.array([track.last_frame for track in tracks], dtype=np.int32),
        last_pose=np.stack([track.last_pose for track in tracks]),
        semantic=np.array([track.semantic for track in tracks], dtype=np.int16),
    )


def _env_path(name: str) -> Path | None:
    value = os.environ.get(name)
    if not value:
        return None
    return Path(value)


def _bump(profile: dict[str, float], name: str, started: float) -> None:
    profile[name] = profile.get(name, 0.0) + (time.perf_counter() - started)


def _print_profile(profile: dict[str, float]) -> None:
    total = sum(profile.values())
    order = (
        "fuse_tsdf",
        "free_space",
        "archive_blocks",
        "unproject",
        "depth_index",
        "observe",
        "cut_mesh_extract",
        "oneformer",
        "retarget",
        "refresh",
        "final_mesh",
        "places",
        "write",
    )
    print("stage seconds (background and foreground may overlap)", flush=True)
    for name in order:
        seconds = profile.get(name, 0.0)
        if seconds <= 0:
            continue
        share = 100.0 * seconds / total if total > 0 else 0.0
        print(f"  {name:18s} {seconds:8.1f}s  {share:5.1f}%", flush=True)
    extras = [name for name in sorted(profile) if name not in order and profile[name] > 0]
    for name in extras:
        seconds = profile[name]
        share = 100.0 * seconds / total if total > 0 else 0.0
        print(f"  {name:18s} {seconds:8.1f}s  {share:5.1f}%", flush=True)
    print(f"  {'total':18s} {total:8.1f}s", flush=True)


class _OneFormer:
    """Long-running OneFormer process. DimOS does not import that stack."""

    def __init__(self, python: Path, script: Path) -> None:
        if not python.is_file():
            raise FileNotFoundError(python)
        if not script.is_file():
            raise FileNotFoundError(script)
        env = os.environ.copy()
        env.pop("LD_LIBRARY_PATH", None)
        env.pop("PYTHONPATH", None)
        self._proc = subprocess.Popen(
            [str(python), str(script)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            env=env,
        )
        if self._line() != "READY":
            raise RuntimeError("oneformer worker did not start")

    def segment(
        self,
        vertices: NDArray[np.float64],
        triangles: NDArray[np.int32],
        colors: NDArray[np.float64],
        stem: Path,
        timeout: float,
    ) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        stem.parent.mkdir(parents=True, exist_ok=True)
        source = stem.with_suffix(".npz")
        destination = stem.parent / f"{stem.name}-labels.npz"
        np.savez(
            source,
            points=np.asarray(vertices, dtype=np.float32),
            triangles=np.asarray(triangles, dtype=np.int32),
            colors=np.asarray(colors, dtype=np.float32),
        )
        assert self._proc.stdin is not None
        self._proc.stdin.write(f"{source}\n{destination}\n")
        self._proc.stdin.flush()
        timed_out = False

        def stop_worker() -> None:
            nonlocal timed_out
            timed_out = True
            self._proc.kill()

        watchdog = Timer(timeout, stop_worker)
        watchdog.start()
        try:
            if self._line() != "DONE":
                raise RuntimeError(f"oneformer worker failed on {source.name}")
        except RuntimeError as exc:
            if timed_out:
                raise TimeoutError(f"OneFormer exceeded {timeout:g}s on {source.name}") from exc
            raise
        finally:
            watchdog.cancel()
            watchdog.join()
        with np.load(destination) as data:
            return data["instance"].astype(np.int64), data["semantic"].astype(np.int64)

    def close(self) -> None:
        if self._proc.stdin is not None:
            self._proc.stdin.close()
        try:
            self._proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self._proc.kill()

    def _line(self) -> str:
        assert self._proc.stdout is not None
        line = self._proc.stdout.readline()
        if line == "" and self._proc.poll() is not None:
            raise RuntimeError(f"oneformer worker exited {self._proc.returncode}")
        return line.strip()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()


if __name__ == "__main__":
    main()
