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

"""Bring the two visits into one metric survey. Keep USD authoring independent."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.survey.alignment import Alignment, fit_alignment, propose_alignment
from dimos.perception.survey.calibration import Anchors, MetricFrame, PhotoSet, calibrate
from dimos.perception.survey.landmarks import Name, Pixel, Reconstruction, Vec3, triangulate
from dimos.perception.survey.lidar import Rig, read_lidar
from dimos.perception.survey.planes import cameras, sparse_tracks
from dimos.perception.survey.stereo import stereo_samples
from dimos.perception.survey.video import Clip, extract_views, reconstruct, sha256


class Tie(BaseModel):
    """The same static feature in the map and in the original (distorted) frames."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    lidar_m: Vec3
    pixels: dict[str, Pixel] = Field(min_length=3)


class Calibration(BaseModel):
    """Optional independent evidence. Use fit ties, a surveyed tag pose, or level matching."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    intrinsics: CameraIntrinsics | None = None
    anchors: Anchors | None = None
    lidar_from_tag: Alignment | None = None
    fit: dict[Name, Tie] = Field(default_factory=dict)
    check: dict[Name, Tie] = Field(default_factory=dict)
    rig: Rig | None = None
    map_stream: str | None = None

    def for_capture(self, capture: Path) -> Calibration:
        """Preserve the lens used during feature extraction when reusing the camera solution."""
        lens = Clip.model_validate_json((capture / "clip.json").read_bytes()).intrinsics
        if self.intrinsics and self.intrinsics != lens:
            raise ValueError("Different intrinsics require registering the original video again")
        return self.model_copy(update={"intrinsics": lens})


def _metric_frame(frame: MetricFrame, transform: Alignment) -> MetricFrame:
    # Keep the original measured lengths and corner detections. Only change basis.
    rotation = transform.rotation * Rotation.from_matrix(np.array(frame.axes)).inv()
    offset = transform.apply(np.array(frame.origin))
    markers = {
        key: marker.model_copy(
            update={
                "corners_m": tuple(
                    tuple(p) for p in rotation.apply(np.asarray(marker.corners_m)) + offset
                )
            }
        )
        for key, marker in frame.markers.items()
    }
    return frame.model_copy(
        update={
            "axes": tuple(tuple(p) for p in transform.rotation.as_matrix()),
            "origin": tuple(
                transform.rotation.inv().apply(-np.array(transform.translation_m)) / transform.scale
            ),
            "markers": markers,
        }
    )


def _align(
    capture: Path, model: Reconstruction, points: np.ndarray, plan: Calibration
) -> tuple[PhotoSet, dict[str, Any]]:
    if plan.fit.keys() & plan.check.keys():
        raise ValueError("Use different static features for fitting and checking")
    ties = plan.fit | plan.check
    if len({t.lidar_m for t in ties.values()}) != len(ties):
        raise ValueError("Repeated LiDAR position in fit or check")
    tracked = {k: triangulate(model, t.pixels) for k, t in ties.items()}
    frame = calibrate(capture, plan.anchors).frame if plan.anchors else None
    scale = frame.scale if frame else None
    alternatives: list[dict[str, Any]] = []
    pairs: dict[str, str] = {}
    tracks = sparse_tracks(capture, model)
    if plan.lidar_from_tag is not None:
        tag = plan.lidar_from_tag
        if frame is None or tag.scale != 1.0 or plan.fit:
            raise ValueError(
                "A surveyed tag pose requires anchors, a rigid transform and no fit ties"
            )
        method = "surveyed tag"
        rotation = tag.rotation * Rotation.from_matrix(np.array(frame.axes))
        transform = Alignment(
            rotation_xyzw=rotation.as_quat().tolist(),
            scale=frame.scale,
            translation_m=(tag.translation_m - rotation.apply(frame.origin) * frame.scale).tolist(),
        )
    elif plan.fit:
        method = "static ties"
        transform = fit_alignment(
            np.array([tracked[k].position for k in plan.fit]),
            np.array([t.lidar_m for t in plan.fit.values()]),
            scale,
        )
    else:
        method = "horizontal levels (proposal)"
        if frame:
            up = np.array(frame.axes[2])
        else:
            # In an upright walkthrough the image's horizontal axis is level
            # even when looking down. Screen-up resolves its sign and the
            # straight path case. Plane normals supply the final vertical.
            axes = np.array([v.camera_from_world for v in model.views.values()])
            right = axes[:, 0]
            up = np.linalg.solve(right.T @ right + np.eye(3), -axes[:, 1].mean(axis=0))
        samples, pairs = stereo_samples(capture, model, tracks)
        transform, alternatives = propose_alignment(samples, points, up, scale=scale)

    tree = cKDTree(points)
    distances = tree.query(transform.apply(tracks))[0]
    report = {
        "method": method,
        "lidar_from_sfm": transform.model_dump(),
        "alternatives": alternatives,
        "stereo_pairs": pairs,
        "sparse_track_distance_m": dict(
            zip(("p50", "p90", "p99"), np.percentile(distances, [50, 90, 99]).tolist(), strict=True)
        ),
        "ties": {
            k: {
                "split": "fit" if k in plan.fit else "check",
                "residual_m": float(
                    np.linalg.norm(transform.apply(tracked[k].position) - tie.lidar_m)
                ),
                "nearest_return_m": float(tree.query(tie.lidar_m)[0]),
                "max_reprojection_px": tracked[k].max_reprojection_px,
                "leave_one_out_m": tracked[k].leave_one_out * transform.scale,
            }
            for k, tie in ties.items()
        },
    }
    views = {name: transform.camera(view) for name, view in model.views.items()}
    return PhotoSet(
        frame=_metric_frame(frame, transform) if frame else None,
        clip_sha256=model.clip_sha256,
        camera_sha256=sha256(capture / "cameras.json"),
        views=views,
        fit=tuple(sorted(views)),
        check=(),
    ), report


def basis_hashes(capture: Path, model_id: int) -> dict[str, str]:
    """The feature descriptors and the exact triangulated structure used for new poses."""
    paths = [capture / "features.db", *sorted((capture / "sparse" / str(model_id)).glob("*.bin"))]
    return {str(path.relative_to(capture)): sha256(path) for path in paths}


def prepare(
    video: Path,
    lidar: Path,
    output: Path,
    *,
    calibration: Calibration | None = None,
    hz: float = 3.0,
    max_size: int = 0,
    threads: int = 4,
    revisits: int = 0,
    exclude: tuple[tuple[int, int], ...] = (),
) -> PhotoSet:
    """Recover cameras, or reuse a registered folder to revise just the alignment.

    Write metric cameras, unmeshed returns and a reproducible alignment report.
    The LiDAR frame supplies metres and Z up. No task or controller enters the fit.
    """
    plan = calibration or Calibration()
    output.mkdir(parents=True, exist_ok=False)
    if video.is_dir():
        if exclude:
            raise ValueError("Exclude intervals before registering the original video")
        capture = video
        plan = plan.for_capture(capture)
        model = cameras(capture)
    else:
        capture = output / "capture"
        extract_views(
            video, capture, hz=hz, max_size=max_size, exclude=exclude, intrinsics=plan.intrinsics
        )
        model = reconstruct(capture, threads=threads, revisits=revisits)
    points, info = read_lidar(lidar, rig=plan.rig, stream=plan.map_stream)
    photos, alignment = _align(capture, model, points, plan)
    np.save(output / "points.npy", points)
    (output / "photos.json").write_text(photos.model_dump_json(indent=2) + "\n")
    report = {
        "video_sha256": model.video_sha256,
        "lidar_sha256": sha256(lidar),
        "camera_sha256": photos.camera_sha256,
        "basis_sha256": basis_hashes(capture, model.model_id),
        "calibration": plan.model_dump(),
        "recording": info,
        "alignment": alignment,
        "registered": len(photos.views),
        "extracted": model.total_views,
        "rms_px": model.rms_point_error_px,
        "points_sha256": sha256(output / "points.npy"),
        "photos_sha256": sha256(output / "photos.json"),
    }
    (output / "survey.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return photos
