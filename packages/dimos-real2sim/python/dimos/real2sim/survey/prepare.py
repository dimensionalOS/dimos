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

from itertools import pairwise
import json
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.real2sim.survey.alignment import Alignment, fit_alignment, propose_alignment
from dimos.real2sim.survey.calibration import Anchors, MetricFrame, PhotoSet, calibrate
from dimos.real2sim.survey.joint import SupportedObject, adjust, observe_tags
from dimos.real2sim.survey.landmarks import (
    CameraView,
    Name,
    Pixel,
    Point,
    Reconstruction,
    Vec3,
    _project,
    triangulate,
)
from dimos.real2sim.survey.lidar import Rig, read_lidar
from dimos.real2sim.survey.planes import cameras, sparse_tracks
from dimos.real2sim.survey.registration import CameraIntrinsics
from dimos.real2sim.survey.stereo import stereo_samples
from dimos.real2sim.survey.video import Clip, extract_views, reconstruct, sha256


class Tie(BaseModel):
    """The same static feature in the map and in the original (distorted) frames."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    lidar_m: Vec3
    pixels: dict[str, Pixel] = Field(min_length=3)


class CameraArc(BaseModel):
    """One connected part of a drifting camera track tied to fixed survey landmarks."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    first: int = Field(ge=0)
    last: int = Field(ge=0)
    fit: dict[Name, Tie] = Field(min_length=3)


def align_arc(
    arc: CameraArc, views: dict[str, CameraView], indices: dict[str, int]
) -> dict[str, Any]:
    """Fit one similarity from metric points to the distorted pixels of an entire camera arc."""
    marks = [
        (label, name, tie.lidar_m, xy)
        for label, tie in arc.fit.items()
        for name, xy in tie.pixels.items()
    ]
    if any(
        name not in views or not arc.first <= indices[name] <= arc.last for _, name, _, _ in marks
    ):
        raise ValueError("Each observation must be a registered fit view in its camera arc")
    cameras = [views[name] for _, name, _, _ in marks]
    points = np.array([xyz for _, _, xyz, _ in marks])
    pixels = np.array([xy for _, _, _, xy in marks])
    if np.linalg.matrix_rank(points - points.mean(axis=0)) < 2:
        raise ValueError("Use non-collinear arc landmarks")

    def errors(x: Point) -> Point:
        # Apply the inverse to the landmarks, leaving measured optics unchanged.
        local = Rotation.from_rotvec(x[:3]).inv().apply(points - x[3:6]) / np.exp(x[6])
        return np.asarray(_project(cameras, local) - pixels, dtype=np.float64).ravel()

    start = np.zeros(7)
    result = least_squares(errors, start, loss="soft_l1")
    if not result.success or np.linalg.matrix_rank(result.jac) < 7:
        raise ValueError("Cannot determine a camera arc similarity from these observations")
    x = result.x
    correction = Alignment(
        rotation_xyzw=Rotation.from_rotvec(x[:3]).as_quat().tolist(),
        translation_m=x[3:6].tolist(),
        scale=float(np.exp(x[6])),
    )
    before, after = (np.linalg.norm(r.reshape(-1, 2), axis=1) for r in (errors(start), result.fun))
    return dict(
        first=arc.first,
        last=arc.last,
        correction=correction.model_dump(),
        observations=[
            dict(
                label=k,
                view=name,
                lidar_m=pos,
                pixel=uv,
                before_px=float(before[i]),
                after_px=float(after[i]),
            )
            for i, (k, name, pos, uv) in enumerate(marks)
        ],
    )


def arc_camera(view: CameraView, index: int, arcs: list[dict[str, Any]]) -> CameraView:
    """Apply the exact same fixed correction to fit and reserved cameras."""
    for arc in arcs:
        if arc["first"] <= index <= arc["last"]:
            return Alignment.model_validate(arc["correction"]).camera(view)
    return view


class Calibration(BaseModel):
    """Optional independent evidence. Use fit ties, a surveyed tag pose, or level matching."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    intrinsics: CameraIntrinsics | None = None
    anchors: Anchors | None = None
    lidar_from_tag: Alignment | None = None
    fit: dict[Name, Tie] = Field(default_factory=dict)
    check: dict[Name, Tie] = Field(default_factory=dict)
    arcs: tuple[CameraArc, ...] = ()
    objects: dict[Name, SupportedObject] = Field(default_factory=dict)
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
    if plan.objects and not (plan.fit or plan.arcs):
        raise ValueError("Joint alignment requires surveyed fit ties or camera arcs")
    if plan.fit.keys() & plan.check.keys() or any(
        arc.fit.keys() & plan.check.keys() for arc in plan.arcs
    ):
        raise ValueError("Use different static features for fitting and checking")
    ties = plan.fit | plan.check
    check_positions = {tie.lidar_m for tie in plan.check.values()}
    if len({t.lidar_m for t in ties.values()}) != len(ties) or any(
        tie.lidar_m in check_positions for arc in plan.arcs for tie in arc.fit.values()
    ):
        raise ValueError("Repeated LiDAR position in fit or check")
    tracked = {k: triangulate(model, t.pixels) for k, t in plan.fit.items()}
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
    # Surveyed ties and tags can establish a transform without a single reliable SfM track.
    percentiles = None
    if len(tracks):
        distances = tree.query(transform.apply(tracks))[0]
        percentiles = dict(
            zip(("p50", "p90", "p99"), np.percentile(distances, [50, 90, 99]).tolist(), strict=True)
        )
    report: dict[str, Any] = {
        "method": method,
        "lidar_from_sfm": transform.model_dump(),
        "alternatives": alternatives,
        "stereo_pairs": pairs,
        "sparse_track_distance_m": percentiles,
    }
    views = {name: transform.camera(view) for name, view in model.views.items()}
    if plan.arcs or plan.objects:
        clip = Clip.model_validate_json((capture / "clip.json").read_bytes())
        indices = {f.image: f.frame_index for f in clip.frames}
        arcs = sorted(plan.arcs, key=lambda arc: arc.first)
        if not arcs:
            extent = (*indices.values(), *(i for interval in clip.excluded for i in interval))
            arcs = [CameraArc(first=min(extent), last=max(extent), fit=plan.fit)]
        if any(a.last >= b.first for a, b in pairwise(arcs)):
            raise ValueError("Choose disjoint camera arcs")
        report["arcs"] = [align_arc(arc, views, indices) for arc in arcs]
        if plan.objects:
            observed = observe_tags(capture, model, plan.objects)
            report["arcs"], report["objects"] = adjust(views, indices, report["arcs"], observed)
        views = {
            name: arc_camera(view, indices[name], report["arcs"]) for name, view in views.items()
        }
    # Fit ties describe the initialization. Check ties measure what an author
    # actually receives, including any arc corrections, in the final metric frame.
    calibrated = model.model_copy(update={"views": views})
    report["ties"] = {}
    for key, tie in ties.items():
        fit = key in plan.fit
        estimate = tracked[key] if fit else triangulate(calibrated, tie.pixels)
        position = transform.apply(estimate.position) if fit else estimate.position
        report["ties"][key] = {
            "split": "fit" if fit else "check",
            "basis": "global" if fit else "final",
            "residual_m": float(np.linalg.norm(position - tie.lidar_m)),
            "nearest_return_m": float(tree.query(tie.lidar_m)[0]),
            "max_reprojection_px": estimate.max_reprojection_px,
            "leave_one_out_m": estimate.leave_one_out * (transform.scale if fit else 1.0),
        }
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
    report: dict[str, Any] = {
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
