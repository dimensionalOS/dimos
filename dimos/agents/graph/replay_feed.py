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

"""Turn ScanNet frames and graph artifacts into the live observation stream.

SceneSync / ScanNet tar layout is an optional replay adapter, imported only when
a scene path is opened.
"""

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
    """Yield Image, pose, and compact depth in the same shape live ingest uses.

    The default path does not read prebuilt object centers. Pass
    ``use_artifact_centers=True`` only as a fallback when segmentation is
    unavailable. RGB, pose, and sparse depth come from the ScanNet tar.
    Artifact detection keys use the scene's original frame index, so stride
    must look up by ``SyncedFrame.index`` (not the post-stride enumerate id).
    """
    if not episode or not str(episode).strip():
        raise ValueError("replay episode is required")
    work = episode_dir or default_episode_dir(episode)
    scene_file = scene_path or default_scene_path(episode)
    detections: dict[int, list] = {}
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
    detections: dict[int, list],
    *,
    stride: int,
    sparse_stride: int,
    max_frames: int,
    use_metric_calibration: bool,
) -> Iterator[GraphObservation]:
    from dimos.mapping.metric.sync import SceneSync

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
            pose = pose_stamped_from_matrix(np.asarray(frame.pose, dtype=np.float64), frame.t)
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
