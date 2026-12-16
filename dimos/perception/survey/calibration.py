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


"""Calibrate ordered marker corners without any robot or task binding."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Literal

import cv2
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from typing_extensions import Self

from dimos.perception.fiducial.marker_pose import create_aruco_detector
from dimos.perception.survey.landmarks import (
    CameraView,
    Pixel,
    Point,
    Reconstruction,
    Vec3,
    _fit,
    _project,
    triangulate,
)
from dimos.perception.survey.planes import Digest, cameras
from dimos.perception.survey.room import Room
from dimos.perception.survey.video import Clip, VideoFrame, sha256


class Anchors(BaseModel):
    """Horizontal reference. The second marker is measured only after scale has been fixed."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    family: Literal["DICT_APRILTAG_36h11", "DICT_4X4_50", "DICT_5X5_100", "DICT_6X6_250"]
    reference: int = Field(ge=0)
    width_m: float = Field(gt=0)
    verify: int = Field(ge=0)
    verify_width_m: float = Field(gt=0)
    others: tuple[int, ...] = ()

    @model_validator(mode="after")
    def distinct(self) -> Self:
        if len(set((self.reference, self.verify, *self.others))) != 2 + len(self.others):
            raise ValueError("Need distinct reference, check and secondary tags")
        return self


class Marker(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    corners_m: tuple[Vec3, Vec3, Vec3, Vec3]
    sides_m: tuple[float, float, float, float]
    rejected_px: dict[str, float] = Field(default_factory=dict)
    worst_px: float
    observations: dict[str, tuple[Pixel, ...]]


class MetricFrame(BaseModel):
    """Transform from sparse coordinates to the horizontal tag frame in metres."""

    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)
    camera_sha256: Digest
    axes: tuple[Vec3, Vec3, Vec3]
    origin: Vec3
    scale: float = Field(gt=0)
    markers: dict[int, Marker]
    anchors: Anchors
    check_error_m: float

    def transform(self, points: Point) -> Point:
        return np.asarray(
            ((points - np.array(self.origin)) @ np.array(self.axes).T) * self.scale, dtype=float
        )


class PhotoSet(BaseModel):
    """Fixed metric optical poses. Use the same split and file across revisions."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    frame: MetricFrame | None = None
    camera_sha256: Digest | None = None
    clip_sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    views: dict[str, CameraView]
    fit: tuple[str, ...]
    check: tuple[str, ...]

    @model_validator(mode="after")
    def split(self) -> Self:
        names = self.fit + self.check
        if not self.fit or len(names) != len(set(names)) or set(names) != self.views.keys():
            raise ValueError("Assign each view exactly once to fit or check")
        if len({(v.width, v.height, v.intrinsics) for v in self.views.values()}) != 1:
            raise ValueError("Use one lens and one resolution per photo set")
        return self

    @classmethod
    def load(cls, folder: Path, calibration: Path) -> Self:
        raw = calibration.read_bytes()
        if "draft" not in json.loads(raw):
            return cls.model_validate_json(raw)
        room = Room.model_validate_json(raw)
        model = cameras(folder)
        if room.draft.camera_sha256 != sha256(folder / "cameras.json"):
            raise ValueError("Room and camera revision disagree")
        axes = np.array(room.draft.axes)
        views = {
            name: CameraView(
                center=tuple(
                    (axes @ (np.array(view.center) - room.draft.origin))
                    * room.survey.metres_per_unit
                ),
                camera_from_world=(np.array(view.camera_from_world) @ axes.T).tolist(),
                intrinsics=view.intrinsics,
                width=view.width,
                height=view.height,
            )
            for name, view in model.views.items()
        }
        check = room.draft.check_images
        return cls(
            clip_sha256=model.clip_sha256,
            views=views,
            check=check,
            fit=tuple(name for name in views if name not in check),
        )

    def frames(self, folder: Path) -> dict[str, VideoFrame]:
        digest = self.frame.camera_sha256 if self.frame else self.camera_sha256
        if digest and sha256(folder / "cameras.json") != digest:
            raise ValueError("Camera revision changed since metric calibration")
        path = folder / "clip.json"
        if sha256(path) != self.clip_sha256:
            raise ValueError("Clip metadata changed")
        frames = {f.image: f for f in Clip.model_validate_json(path.read_bytes()).frames}
        if self.views.keys() - frames.keys():
            raise ValueError("Unknown source image")
        selected = [frames[name] for name in self.views]
        if len({f.sha256 for f in selected}) != len(selected) or len(
            {f.frame_index for f in selected}
        ) != len(selected):
            raise ValueError("Repeated source frame in photo set")
        return frames


class DepthSet(BaseModel):
    """Registered optical-axis depth on the rectified PhotoSet rays. Zero means unknown."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    calibration_sha256: Digest
    split: Literal["fit", "check"]
    kind: Literal["sensor", "prediction", "stereo"]
    source: str = Field(min_length=1)
    axial_metres: dict[str, Digest]

    def read(self, folder: Path, name: str, view: CameraView) -> NDArray[np.float32]:
        path = folder / f"{name}.reference.npy"
        if sha256(path) != self.axial_metres[name]:
            raise ValueError(f"Depth bytes changed for {name}")
        depth = np.load(path, allow_pickle=False)
        if (
            depth.dtype != np.float32
            or depth.shape != (view.height, view.width)
            or not np.isfinite(depth).all()
            or (depth < 0).any()
        ):
            raise ValueError("Expected registered float32 axial metres with zero for unknown")
        return np.asarray(depth, dtype=np.float32)


def detect_corners(
    folder: Path, model: Reconstruction, anchors: Anchors
) -> dict[int, dict[str, tuple[Pixel, ...]]]:
    """Original pixel coordinates, clockwise from the code-oriented top left."""
    return _detect(
        folder, model, anchors.family, (anchors.reference, anchors.verify, *anchors.others)
    )


def _detect(
    folder: Path, model: Reconstruction, family: str, marker_ids: tuple[int, ...]
) -> dict[int, dict[str, tuple[Pixel, ...]]]:
    detector = create_aruco_detector(family)
    params = detector.getDetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector.setDetectorParameters(params)
    result: dict[int, dict[str, tuple[Pixel, ...]]] = {i: {} for i in marker_ids}
    for name in sorted(model.views):
        gray = cv2.imread(str(folder / "images" / name), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError(f"Unable to decode registered frame {name}")
        quads, ids, _ = detector.detectMarkers(gray)
        if ids is None:
            continue
        for raw, quad in zip(ids.flat, quads, strict=True):
            tag = int(raw)
            if tag not in result:
                continue
            if name in result[tag]:
                raise ValueError(f"{name}: ambiguous marker ID {tag}")
            pts = quad.reshape(4, 2).astype(float) + 0.5
            if min(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)) < 12:
                continue
            result[tag][name] = tuple((float(x), float(y)) for x, y in pts)
    return result


def _sides(q: Point) -> Point:
    return np.asarray(np.linalg.norm(q - np.roll(q, -1, axis=0), axis=1), dtype=float)


def _corners(
    model: Reconstruction, tag: int, observed: dict[str, tuple[Pixel, ...]]
) -> tuple[Point, dict[str, float], float]:
    observations = observed.copy()
    if len(observations) < 3:
        raise ValueError(
            f"Marker {tag}: need three registered views. Check family, visibility and baseline."
        )
    rejects: dict[str, float] = {}
    # Discard whole detections, never individual corners, with a bounded outlier budget.
    for _ in range(len(observations) // 3):
        views = [model.views[k] for k in observations]
        scores = np.zeros(len(views))
        for j in range(4):
            marks = {name: quad[j] for name, quad in observations.items()}
            xyz = _fit(model, marks, limit_px=float("inf")).position
            scores = np.maximum(
                scores, np.linalg.norm(_project(views, xyz) - list(marks.values()), axis=1)
            )
        i = int(np.argmax(scores))
        if scores[i] <= 4 or len(views) <= 3:
            break
        name = list(observations)[i]
        rejects[name] = float(scores[i])
        del observations[name]
    corners = [
        triangulate(model, {name: quad[j] for name, quad in observations.items()}) for j in range(4)
    ]
    return (
        np.stack([c.position for c in corners]),
        rejects,
        max(c.max_reprojection_px for c in corners),
    )


def measure_markers(
    capture: Path, photos: PhotoSet, family: str, marker_ids: tuple[int, ...]
) -> dict[int, Marker]:
    """Triangulate the printed outer squares from fit views in an existing metric frame.

    No nominal size is an input. Every side is a measurement in that frame.
    """
    photos.frames(capture)
    model = cameras(capture).model_copy(update={"views": {k: photos.views[k] for k in photos.fit}})
    found = _detect(capture, model, family, marker_ids)
    measured = {}
    for tag, observations in found.items():
        xyz, rejected, error = _corners(model, tag, observations)
        measured[tag] = Marker(
            corners_m=xyz.tolist(),
            sides_m=_sides(xyz).tolist(),
            observations=observations,
            rejected_px=rejected,
            worst_px=error,
        )
    return measured


def marker_frame(
    model: Reconstruction,
    camera_sha256: str,
    anchors: Anchors,
    detections: dict[int, dict[str, tuple[Pixel, ...]]],
) -> MetricFrame:
    rejects: dict[int, dict[str, float]] = {}
    raw: dict[int, Point] = {}
    errors: dict[int, float] = {}
    for tag in (anchors.reference, anchors.verify, *anchors.others):
        raw[tag], rejects[tag], errors[tag] = _corners(model, tag, detections[tag])
    q = raw[anchors.reference]
    lengths = _sides(q)
    if lengths.min() < 1e-8 or lengths.max() / lengths.min() > 1.1:
        raise ValueError(
            "Reference tag is distorted or degenerate. Check corner order and calibration"
        )
    scale = anchors.width_m / float(lengths.mean())
    x = q[1] + q[2] - q[0] - q[3]
    x /= np.linalg.norm(x)
    z = np.cross(x, q[0] + q[1] - q[2] - q[3])
    if np.linalg.norm(z) < 1e-9:
        raise ValueError("Degenerate tag plane")
    z /= np.linalg.norm(z)
    axes = np.stack((x, np.cross(z, x), z))
    origin = q.mean(axis=0)
    markers = {}
    for tag, points in raw.items():
        local = (points - origin) @ axes.T * scale
        markers[tag] = Marker(
            corners_m=local.tolist(),
            sides_m=_sides(local).tolist(),
            observations=detections[tag].copy(),
            rejected_px=rejects[tag],
            worst_px=errors[tag],
        )
    return MetricFrame(
        camera_sha256=camera_sha256,
        anchors=anchors,
        axes=axes.tolist(),
        origin=origin.tolist(),
        scale=scale,
        markers=markers,
        check_error_m=float(np.mean(markers[anchors.verify].sides_m)) - anchors.verify_width_m,
    )


def calibrate(capture: Path, anchors: Anchors) -> PhotoSet:
    """Use only the supplied fit capture. A length check never constrains a pose or scale."""
    model = cameras(capture)
    frame = marker_frame(
        model, sha256(capture / "cameras.json"), anchors, detect_corners(capture, model, anchors)
    )
    views = {
        name: CameraView(
            center=frame.transform(np.array(v.center)).tolist(),
            camera_from_world=(np.array(v.camera_from_world) @ np.array(frame.axes).T).tolist(),
            intrinsics=v.intrinsics,
            width=v.width,
            height=v.height,
        )
        for name, v in model.views.items()
    }
    return PhotoSet(
        clip_sha256=model.clip_sha256, views=views, fit=tuple(sorted(views)), check=(), frame=frame
    )
