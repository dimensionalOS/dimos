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

"""Replay adapters that publish the same observation stream the live path consumes.

Preferred for hermetic tests: :func:`iter_synthetic_observations` (no tar).
Optional ScanNet adapter: :func:`iter_replay_observations` via ``SceneSync``.
"""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.agents.graph.artifacts import (
    default_episode_dir,
    default_scene_path,
    detections_by_frame,
)
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    pose_stamped_from_matrix,
    sparsify_depth,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def iter_synthetic_observations(
    *,
    n_frames: int = 2,
    height: int = 8,
    width: int = 8,
    sparse_stride: int = 1,
    detections: Sequence[Sequence[GraphDetection]] | None = None,
    color_intrinsic: NDArray[np.float64] | None = None,
    depth_intrinsic: NDArray[np.float64] | None = None,
    depth_mm: int = 1200,
) -> Iterator[GraphObservation]:
    """Yield fake color/pose/sparse_depth observations for hermetic production tests.

    Shape matches the live M20 stream contract. No ScanNet tar or SceneSync.
    """
    if n_frames < 1:
        return
    k = color_intrinsic
    if k is None:
        k = np.array(
            [
                [float(width), 0.0, float(width) / 2.0],
                [0.0, float(height), float(height) / 2.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
    dk = depth_intrinsic if depth_intrinsic is not None else k
    for frame_id in range(n_frames):
        t = float(frame_id) + 1.0
        rgb = np.zeros((height, width, 3), dtype=np.uint8)
        rgb[:, :] = (10 + frame_id * 5, 20, 30)
        color = Image.from_numpy(rgb, format=ImageFormat.RGB, ts=t)
        depth = Image.from_numpy(
            np.full((height, width), int(depth_mm), dtype=np.uint16),
            format=ImageFormat.DEPTH16,
            ts=t,
        )
        if sparse_stride > 1:
            depth = sparsify_depth(depth, sparse_stride)
        matrix = np.eye(4, dtype=np.float64)
        matrix[0, 3] = float(frame_id) * 0.1
        pose = pose_stamped_from_matrix(matrix, ts=t)
        dets: list[GraphDetection] = []
        if detections is not None and frame_id < len(detections):
            dets = list(detections[frame_id])
        yield GraphObservation(
            frame_id=frame_id,
            t=t,
            color=color,
            pose=pose,
            sparse_depth=depth,
            detections=dets,
            color_intrinsic=np.asarray(k, dtype=np.float64),
            depth_intrinsic=np.asarray(dk, dtype=np.float64),
        )


def iter_replay_observations(
    *,
    episode: str,
    episode_dir: Path | None = None,
    scene_path: Path | None = None,
    stride: int = 10,
    sparse_stride: int = 8,
    max_frames: int = 0,
    use_artifact_centers: bool = False,
) -> Iterator[GraphObservation]:
    """Optional ScanNet adapter: yield the same observation shape as live ingest.

    Prefer :func:`iter_synthetic_observations` for hermetic tests. This path opens
    a ScanNet-format tar via ``SceneSync`` only when ``scene_path`` / episode
    resolves. Artifact detection keys use the scene's original frame index, so
    stride must look up by ``SyncedFrame.index`` (not the post-stride enumerate id).
    """
    if not episode or not str(episode).strip():
        raise ValueError("replay episode is required")
    work = episode_dir or default_episode_dir(episode)
    scene_file = scene_path or default_scene_path(episode)
    detections: dict[int, list[Any]] = {}
    if use_artifact_centers and (work / "moshi-objects" / "objects.json").is_file():
        detections = detections_by_frame(work)
    if scene_file.exists():
        yield from _iter_scene(
            scene_file,
            detections,
            stride=stride,
            sparse_stride=sparse_stride,
            max_frames=max_frames,
            use_metric_calibration=True,
        )
        return
    if not detections:
        raise FileNotFoundError(
            f"no ScanNet scene at {scene_file}"
            + (f" and no objects.json under {work}" if use_artifact_centers else "")
        )
    frame_ids = sorted(detections)
    if max_frames:
        frame_ids = frame_ids[:max_frames]
    for frame_id in frame_ids:
        yield GraphObservation(
            frame_id=frame_id,
            t=float(frame_id),
            detections=list(detections[frame_id]),
        )


def _iter_scene(
    scene_path: Path,
    detections: dict[int, list[Any]],
    *,
    stride: int,
    sparse_stride: int,
    max_frames: int,
    use_metric_calibration: bool,
) -> Iterator[GraphObservation]:
    from dimos.agents.graph.scannet_sync import SceneSync

    scene = SceneSync(scene_path)
    try:
        scheduled = list(scene.frames[:: max(stride, 1)])
        if max_frames:
            scheduled = scheduled[:max_frames]
        color_k = np.asarray(scene.color_intrinsic, dtype=np.float64)
        depth_k = np.asarray(scene.depth_intrinsic, dtype=np.float64)
        for frame in scheduled:
            # Artifact obs_regions / tracks use the original ScanNet frame index.
            frame_id = int(frame.index)
            color = scene.color(frame)
            depth = sparsify_depth(scene.depth(frame), sparse_stride)
            pose_matrix = np.asarray(frame.pose, dtype=np.float64) @ np.asarray(
                scene.depth_extrinsic, dtype=np.float64
            )
            pose = pose_stamped_from_matrix(pose_matrix, frame.t)
            yield GraphObservation(
                frame_id=frame_id,
                t=float(frame.t),
                color=color,
                pose=pose,
                sparse_depth=depth,
                detections=list(detections.get(frame_id) or []),
                color_intrinsic=color_k if use_metric_calibration else None,
                depth_intrinsic=depth_k if use_metric_calibration else None,
            )
    finally:
        scene.close()
