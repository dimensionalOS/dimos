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

"""Turn ScanNet frames and graph artifacts into the live observation stream."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import numpy as np

from dimos.agents.graph.artifacts import (
    default_episode_dir,
    default_scene_path,
    detections_by_frame,
)
from dimos.agents.graph.observation import (
    GraphObservation,
    pose_stamped_from_matrix,
    sparsify_depth,
)
from dimos.mapping.metric.sync import SceneSync


def iter_replay_observations(
    *,
    episode: str,
    episode_dir: Path | None = None,
    scene_path: Path | None = None,
    stride: int = 10,
    sparse_stride: int = 8,
    max_frames: int = 0,
) -> Iterator[GraphObservation]:
    """Yield Image, pose, and compact depth in the same shape live ingest uses.

    Object centers come from already-built graph artifacts when those files
    exist. RGB, pose, and sparse depth come from the ScanNet tar when present.
    """
    work = episode_dir or default_episode_dir(episode)
    scene_file = scene_path or default_scene_path(episode)
    detections = (
        detections_by_frame(work) if (work / "moshi-objects" / "objects.json").is_file() else {}
    )
    if scene_file.exists():
        yield from _iter_scene(
            scene_file,
            detections,
            stride=stride,
            sparse_stride=sparse_stride,
            max_frames=max_frames,
        )
        return
    if not detections:
        raise FileNotFoundError(
            f"no ScanNet scene at {scene_file} and no objects.json under {work}"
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
    detections: dict[int, list],
    *,
    stride: int,
    sparse_stride: int,
    max_frames: int,
) -> Iterator[GraphObservation]:
    scene = SceneSync(scene_path)
    try:
        scheduled = list(scene.frames[:: max(stride, 1)])
        if max_frames:
            scheduled = scheduled[:max_frames]
        intrinsic = np.asarray(scene.color_intrinsic, dtype=np.float64)
        for frame_id, frame in enumerate(scheduled):
            color = scene.color(frame)
            depth = sparsify_depth(scene.depth(frame), sparse_stride)
            pose = pose_stamped_from_matrix(np.asarray(frame.pose, dtype=np.float64), frame.t)
            yield GraphObservation(
                frame_id=frame_id,
                t=float(frame.t),
                color=color,
                pose=pose,
                sparse_depth=depth,
                detections=list(detections.get(frame_id) or []),
                color_intrinsic=intrinsic,
            )
    finally:
        scene.close()
