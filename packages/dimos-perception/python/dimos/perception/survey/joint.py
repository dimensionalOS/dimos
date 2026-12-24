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

"""Bundle adjustment of metric camera arcs and objects resting on surveyed supports."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from dimos.perception.survey.alignment import Alignment
from dimos.perception.survey.calibration import _detect
from dimos.perception.survey.landmarks import (
    CameraView,
    Name,
    Pixel,
    Point,
    Reconstruction,
    Vec3,
    _project,
)


class LandmarkTrack(BaseModel):
    """Object-frame location in metres and the same feature marked in raw capture pixels."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    local_m: Vec3
    pixels: dict[str, Pixel] = Field(min_length=2)


class SquareTag(BaseModel):
    """A flat square code at the object origin, +X right and +Y up on the printed page."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    family: str
    marker_id: int = Field(ge=0)
    width_m: float = Field(gt=0)


class SupportedObject(BaseModel):
    """Estimate XY and yaw about Z. The origin remains at the measured support height."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    position_m: Vec3
    yaw_rad: float
    tracks: dict[Name, LandmarkTrack] = Field(default_factory=dict)
    tag: SquareTag | None = None


def observe_tags(
    capture: Path, model: Reconstruction, objects: dict[str, SupportedObject]
) -> dict[str, SupportedObject]:
    """Collect code-oriented corners from registered fit photographs, once per family."""
    tags = [obj.tag for obj in objects.values() if obj.tag]
    detections = {
        family: _detect(
            capture, model, family, tuple(t.marker_id for t in tags if t.family == family)
        )
        for family in sorted({tag.family for tag in tags})
    }
    observed = dict(objects)
    for name, obj in objects.items():
        if tag := obj.tag:
            quads = detections[tag.family][tag.marker_id]
            h = tag.width_m / 2
            tracks = {
                f"tag_{j}": LandmarkTrack(
                    local_m=(u, v, 0), pixels={k: q[j] for k, q in quads.items()}
                )
                for j, (u, v) in enumerate(((-h, h), (h, h), (h, -h), (-h, -h)))
            }
            observed[name] = obj.model_copy(update={"tracks": obj.tracks | tracks})
    return observed


def adjust(
    views: dict[str, CameraView],
    indices: dict[str, int],
    fixed: list[dict[str, Any]],
    objects: dict[str, SupportedObject],
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Optimize all arc similarities and object poses in the same reprojection objective.

    Each initial arc carries its observed map correspondences. Objects can be seen in
    several arcs and in unmodified global views. Every observation of an object refers
    to one shared metric pose. Never introduce a per-image object displacement.
    """
    names = list(objects)
    # The group after the last arc is the fixed part of the survey.
    groups = {
        name: next(
            (j for j, arc in enumerate(fixed) if arc["first"] <= indices[name] <= arc["last"]),
            len(fixed),
        )
        for name in views
    }
    rows = [
        (mark["view"], mark["label"], len(names), mark["lidar_m"], mark["pixel"])
        for arc in fixed
        for mark in arc["observations"]
    ]
    for j, key in enumerate(names):
        obj = objects[key]
        local = np.array([t.local_m for t in obj.tracks.values()])
        if len(local) < 2 or not np.any(np.ptp(local[:, :2], axis=0)):
            raise ValueError(f"{key} needs distinct XY landmarks to observe yaw")
        for label, track in obj.tracks.items():
            for image, uv in track.pixels.items():
                if image not in views:
                    raise ValueError(f"{image} is outside the registered fit photographs")
                view = views[image]
                if not (0 <= uv[0] < view.width and 0 <= uv[1] < view.height):
                    raise ValueError(f"{image} mark outside the original image")
                rows.append((image, label, j, track.local_m, uv))

    cameras = [views[r[0]] for r in rows]
    arc_index = np.array([groups[r[0]] for r in rows])
    object_index = np.array([r[2] for r in rows])
    xyz = np.array([r[3] for r in rows], dtype=float)
    pixels = np.array([r[4] for r in rows], dtype=float)
    poses = np.array([(*obj.position_m, obj.yaw_rad) for obj in objects.values()])
    seed = [Alignment.model_validate(arc["correction"]) for arc in fixed]
    initial = np.array(
        [(*pose.rotation.as_rotvec(), *pose.translation_m, np.log(pose.scale)) for pose in seed]
    )
    split = initial.size
    start = np.r_[initial.ravel(), poses[:, [0, 1, 3]].ravel()]

    def residual(x: Point) -> Point:
        # Project by transforming world points back to the original camera basis.
        # The final identity row represents surveyed landmarks or fixed cameras.
        arc = np.vstack((x[:split].reshape(-1, 7), np.zeros(7)))
        pose = np.vstack((x[split:].reshape(-1, 3), np.zeros(3)))
        yaw = Rotation.from_euler("z", pose[:, 2:3]).as_matrix()
        translation = np.column_stack((pose[:, :2], np.r_[poses[:, 2], 0]))
        world = np.einsum("ijk,ik->ij", yaw[object_index], xyz) + translation[object_index]
        rotation = Rotation.from_rotvec(arc[:, :3]).inv().as_matrix()
        local = np.einsum("ijk,ik->ij", rotation[arc_index], world - arc[arc_index, 3:6])
        local /= np.exp(arc[arc_index, 6:7])
        return np.asarray(_project(cameras, local) - pixels, dtype=float).ravel()

    solution = least_squares(residual, start, loss="soft_l1", x_scale="jac")
    if not solution.success or np.linalg.matrix_rank(solution.jac) < len(start):
        raise ValueError("Camera and object observations do not determine a joint solution")
    before, after = (
        np.linalg.norm(errors.reshape(-1, 2), axis=1) for errors in (residual(start), solution.fun)
    )
    arcs = []
    offset = 0
    for a, params in zip(fixed, solution.x[:split].reshape(-1, 7), strict=True):
        correction = Alignment(
            rotation_xyzw=Rotation.from_rotvec(params[:3]).as_quat().tolist(),
            translation_m=params[3:6].tolist(),
            scale=float(np.exp(params[6])),
        )
        observations = [
            dict(mark, independent_px=mark["after_px"], after_px=after[offset + i])
            for i, mark in enumerate(a["observations"])
        ]
        offset += len(observations)
        arcs.append(dict(a, correction=correction.model_dump(), observations=observations))
    results = {}
    for j, (x, y, angle) in enumerate(solution.x[split:].reshape(-1, 3)):
        results[names[j]] = dict(
            position_m=[x, y, poses[j, 2]],
            yaw_rad=angle,
            observations=[
                dict(
                    view=rows[i][0],
                    label=rows[i][1],
                    pixel=pixels[i].tolist(),
                    independent_px=before[i],
                    after_px=after[i],
                )
                for i in np.flatnonzero(object_index == j)
            ],
        )
    return arcs, results
