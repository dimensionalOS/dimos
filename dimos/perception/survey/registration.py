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


"""Register a separately recorded navigation map against surveyed static points."""

from __future__ import annotations

import argparse
import hashlib
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field, model_validator
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from typing_extensions import Self

from dimos.manipulation.grasping.tote import TableFixture
from dimos.mapping.relocalization.utils import load_premap, map_cloud_stream
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.survey.landmarks import MetricSurvey, Name, Vec3
from dimos.perception.survey.tabletop import RIM, table_frame


class MapReview(BaseModel):
    """Corresponding static points picked on the robot's metric, gravity-aligned map."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    frame_id: str = Field(min_length=1)
    fit: dict[Name, Vec3] = Field(min_length=4)
    check: dict[Name, Vec3] = Field(min_length=2)
    max_error_m: float = Field(gt=0)
    max_pick_distance_m: float = Field(gt=0)

    @model_validator(mode="after")
    def distinct(self) -> Self:
        if self.fit.keys() & self.check.keys():
            raise ValueError("Registration and check landmarks must be disjoint")
        marks = self.fit | self.check
        if len(set(marks.values())) != len(marks):
            raise ValueError("Repeated map position")
        if set(RIM) & marks.keys():
            raise ValueError("Movable rim points cannot establish the static map frame")
        return self


class MapAlignment(BaseModel):
    """workspace_from_map applied to points in metres. No scale or roll/pitch fit."""

    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    source_frame: str
    translation_m: Vec3
    yaw_rad: float
    fit_errors_m: dict[str, float]
    check_errors_m: dict[str, float]
    nearest_returns_m: dict[str, float]
    survey_sha256: str
    fixture_sha256: str
    source_points_sha256: str
    registered_points_sha256: str

    def apply(self, points: NDArray[np.float32] | NDArray[np.float64]) -> NDArray[np.float64]:
        return np.asarray(
            Rotation.from_euler("z", self.yaw_rad).apply(points) + self.translation_m,
            dtype=np.float64,
        )


def align_map(
    cloud: PointCloud2,
    review: MapReview,
    landmarks_m: dict[str, Vec3],
    *,
    survey_sha256: str,
    fixture_sha256: str,
) -> MapAlignment:
    """Minimize horizontal point error and fit vertical offset only on fit observations."""
    if cloud.frame_id != review.frame_id:
        raise ValueError(
            f"Review frame {review.frame_id} differs from cloud frame {cloud.frame_id}"
        )
    points = cloud.points_f32()
    if not len(points) or not np.isfinite(points).all():
        raise ValueError("Map must contain finite points")
    marks = review.fit | review.check
    if missing := marks.keys() - landmarks_m.keys():
        raise ValueError(f"Missing corresponding surveyed landmarks {sorted(missing)}")
    source = np.asarray(list(marks.values()), dtype=np.float64)
    target = np.asarray([landmarks_m[k] for k in marks], dtype=np.float64)
    if len(set(landmarks_m[k] for k in marks)) != len(marks) or not np.isfinite(target).all():
        raise ValueError("Expected distinct finite surveyed positions")
    distances = cKDTree(points).query(source)[0]
    nearest = dict(zip(marks, distances.tolist(), strict=True))
    if max(distances) > review.max_pick_distance_m:
        raise ValueError(f"No map return near {max(nearest, key=nearest.__getitem__)}")
    count = len(review.fit)
    left, right = source[:count], target[:count]
    a = left - left.mean(axis=0)
    b = right - right.mean(axis=0)
    # Two-dimensional orthogonal Procrustes, determinant +1. Reject a line of
    # fit points which cannot distinguish a reflection or a swapped corner.
    for xy in (a[:, :2], b[:, :2]):
        if np.linalg.svd(xy, compute_uv=False)[1] <= review.max_error_m * np.sqrt(count):
            raise ValueError("Registration points must span two horizontal directions")
    c = a[:, :2].T @ b[:, :2]
    yaw = float(np.arctan2(c[0, 1] - c[1, 0], np.trace(c)))
    rotation = Rotation.from_euler("z", yaw)
    offset = right.mean(axis=0) - rotation.apply(left.mean(axis=0))
    errors = dict(
        zip(
            marks,
            np.linalg.norm(rotation.apply(source) + offset - target, axis=1).tolist(),
            strict=True,
        )
    )
    worst = max(errors, key=errors.__getitem__)
    if errors[worst] > review.max_error_m:
        raise ValueError(
            f"{'Check' if worst in review.check else 'Fit'} point {worst} residual {errors[worst]:.4f} m exceeds {review.max_error_m} m"
        )
    return MapAlignment(
        source_frame=review.frame_id,
        translation_m=tuple(offset),
        yaw_rad=yaw,
        fit_errors_m={k: errors[k] for k in review.fit},
        check_errors_m={k: errors[k] for k in review.check},
        nearest_returns_m=nearest,
        survey_sha256=survey_sha256,
        fixture_sha256=fixture_sha256,
        source_points_sha256=hashlib.sha256(points.tobytes()).hexdigest(),
        registered_points_sha256=hashlib.sha256(
            (rotation.apply(points) + offset).astype(np.float32).tobytes()
        ).hexdigest(),
    )


def register_survey(
    recording: Path,
    survey: Path,
    fixture: Path,
    review: MapReview,
    output: Path,
    *,
    stream: str | None = None,
) -> MapAlignment:
    """Write an ordinary PremapModule recording. No live robot connection is used."""
    data = survey.read_bytes()
    measured = MetricSurvey.model_validate_json(data)
    layout = TableFixture.model_validate_json(fixture.read_bytes())
    if (
        layout.survey_sha256 != hashlib.sha256(data).hexdigest()
        or layout.video_sha256 != measured.video_sha256
    ):
        raise ValueError("The layout does not belong to this survey")
    if not measured.check_errors_m and not measured.image_errors_px:
        raise ValueError("Keep an independent length or view for checking the phone reconstruction")
    cloud = load_premap(str(recording.resolve(strict=True)), stream)
    alignment = align_map(
        cloud,
        review,
        table_frame(measured, layout),
        survey_sha256=layout.survey_sha256,
        fixture_sha256=hashlib.sha256(layout.model_dump_json().encode()).hexdigest(),
    )
    transformed = PointCloud2.from_numpy(
        alignment.apply(cloud.points_f32()).astype(np.float32), frame_id="map", timestamp=cloud.ts
    )
    output.mkdir(exist_ok=False, parents=True)
    with SqliteStore(path=output / "map.db") as store:
        store.stream(map_cloud_stream("survey", slashed=False), PointCloud2).append(
            transformed, ts=cloud.ts
        )
    (output / "landmarks.json").write_text(review.model_dump_json(indent=2) + "\n")
    (output / "alignment.json").write_text(alignment.model_dump_json(indent=2) + "\n")
    return alignment


def registered_cloud(directory: Path, layout: TableFixture) -> PointCloud2:
    """Reject a swapped premap, a stale alignment or a map for another survey."""
    result = MapAlignment.model_validate_json((directory / "alignment.json").read_bytes())
    if result.survey_sha256 != layout.survey_sha256:
        raise ValueError("Premap belongs to another survey")
    if result.fixture_sha256 != hashlib.sha256(layout.model_dump_json().encode()).hexdigest():
        raise ValueError("The reviewed layout changed after map registration")
    cloud = load_premap(str((directory / "map.db").resolve(strict=True)))
    if (
        cloud.frame_id != "map"
        or hashlib.sha256(cloud.points_f32().tobytes()).hexdigest()
        != result.registered_points_sha256
    ):
        raise ValueError("Premap differs from the registered cloud")
    return cloud


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("recording", "survey", "layout", "review", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--stream", help="Optional cloud stream on a multi-map recording")
    args = parser.parse_args()
    result = register_survey(
        args.recording,
        args.survey,
        args.layout,
        MapReview.model_validate_json(args.review.read_bytes()),
        args.output,
        stream=args.stream,
    )
    print(result.model_dump_json(indent=2))


if __name__ == "__main__":
    main()
