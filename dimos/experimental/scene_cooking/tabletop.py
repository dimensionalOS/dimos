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

"""Fit one portable tabletop task to an offline, metric landmark survey."""

from dataclasses import dataclass
import hashlib
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.experimental.scene_cooking.landmarks import CameraView, MetricSurvey
from dimos.simulation.scenes.kitchen_living.table import SMALL_SIZE, TableFixture, TableObstacle

# Starting at the left of the near edge, continue right then away from the operator.
TABLE = ("near_left", "near_right", "far_right", "far_left")
RIM = ("rim_a", "rim_b", "rim_c", "rim_d")
FLOOR = ("foot_left", "foot_right")


def _rectangle(
    points: NDArray[np.float64],
) -> tuple[NDArray[np.float64], NDArray[np.float64], float]:
    a, b, c, d = points
    x = (a + b - c - d) / 2
    y = (b + c - a - d) / 2
    size = np.array([np.linalg.norm(x), np.linalg.norm(y)])
    if min(size) < 0.04:
        raise ValueError("Degenerate rectangle")
    x = x / size[0]
    z = np.cross(x, y / size[1])
    if np.linalg.norm(z) < 0.95:
        raise ValueError("Check rectangle corner order")
    z /= np.linalg.norm(z)
    axes = np.stack([x, np.cross(z, x), z])
    corners = np.array([[1, -1], [1, 1], [-1, 1], [-1, -1]]) * size / 2
    residual = points - points.mean(axis=0) - corners @ axes[:2]
    return size, axes, float(np.max(np.linalg.norm(residual, axis=1)))


def fit_table(
    path: Path,
    *,
    clear_interval_m: tuple[float, float],
    review: str,
    clear_depth_m: tuple[float, float] | None = None,
    obstacles_m: dict[str, tuple[float, float, float]] | None = None,
) -> TableFixture:
    """Locate a level support and tote using rim corners and two visible floor contacts.

    The two floor marks give a height under the level-support assumption.
    Review the approach separately. Hidden space, mass, inside rim geometry
    and friction are not observable from these correspondences. For each
    fixed exclusion give a top centre landmark and reviewed full extents
    in metres. Its box is aligned with the table and sits on the surface.
    """
    raw = path.read_bytes()
    survey = MetricSurvey.model_validate_json(raw)
    names = TABLE + RIM + FLOOR
    if missing := set(names) - survey.landmarks.keys():
        raise ValueError(f"Missing reviewed points {sorted(missing)}")
    marks = [survey.landmarks[name] for name in names]
    points = np.asarray([pt.position_m for pt in marks])
    top, rim, feet = points[:4], points[4:8], points[8:]
    size, basis, table_error = _rectangle(top)
    box, rotation, rim_error = _rectangle(rim)
    origin = top.mean(axis=0)
    height = (origin - feet) @ basis[2]
    local = (rim - origin) @ basis.T
    x, y, z = local.mean(axis=0)
    if np.linalg.norm(feet[0] - feet[1]) < 0.20 or np.ptp(height) > 0.015:
        raise ValueError("Review two separate level floor contacts")
    if (
        min(height) < 0
        or min(local[:, 2]) < 0
        or basis[2] @ rotation[2] < 0.99
        or np.ptp(local[:, 2]) > 0.015
    ):
        raise ValueError("Inconsistent corner order or tilted tote")
    obstacles = []
    for key, extent in sorted((obstacles_m or {}).items()):
        if key in names or key not in survey.landmarks:
            raise ValueError(f"{key} needs a separate obstacle landmark")
        landmark = survey.landmarks[key]
        marks.append(landmark)
        ox, oy, oz = (landmark.position_m - origin) @ basis.T
        obstacle = TableObstacle(landmark=key, offset_m=(ox - x, oy - y), size_m=extent)
        if not 0 < oz <= obstacle.size_m[2]:
            raise ValueError(f"{key} top must be above the surface and inside its reviewed box")
        obstacles.append(obstacle)
    return TableFixture(
        video_sha256=survey.video_sha256,
        survey_sha256=hashlib.sha256(raw).hexdigest(),
        table_m=(float(size[0]), float(size[1]), float(height.mean())),
        rim_envelope_m=(float(box[0]), float(box[1]), float(z)),
        pickup_m=(float(x), float(y)),
        yaw_rad=float(np.arctan2(basis[1] @ rotation[0], basis[0] @ rotation[0])),
        clear_interval_m=clear_interval_m,
        clear_depth_m=clear_depth_m,
        obstacles=tuple(obstacles),
        review=review,
        scale_sensitivity=survey.scale_sensitivity,
        landmark_sensitivity_m=max(pt.leave_one_out_m for pt in marks),
        fit_error_m=max(table_error, rim_error),
    )


@dataclass(frozen=True)
class TableProjection:
    """Image pixels for the proxy geometry. Each box has bottom and top faces."""

    table: NDArray[np.float64]
    rim: NDArray[np.float64]
    patch: NDArray[np.float64]
    obstacles: dict[str, NDArray[np.float64]]


def project_fixture(
    survey: MetricSurvey, layout: TableFixture, camera: CameraView
) -> TableProjection:
    """Project the fitted table, simulated tote rim and allowed centres into a camera.

    Each polygon contains four pixels in near-left to far-left order.
    Use the proxy's actual dimensions. Connecting the clicked corners
    would conceal tilt, template error and a reversed task frame.
    """
    top = np.asarray([survey.landmarks[key].position_m for key in TABLE])
    _, basis, _ = _rectangle(top)
    centre = top.mean(axis=0)

    def pixels(xy: NDArray[np.float64], height: float = 0.0) -> NDArray[np.float64]:
        world = centre + xy @ basis[:2] + height * basis[2]
        return np.stack([camera.project(p / survey.metres_per_unit) for p in world])

    corners = np.array([[1, -1], [1, 1], [-1, 1], [-1, -1]], dtype=np.float64) * 0.5
    table = pixels(corners * layout.table_m[:2])
    c, s = np.cos(layout.yaw_rad), np.sin(layout.yaw_rad)
    rim = pixels(
        (corners * SMALL_SIZE[:2]) @ np.array([[c, s], [-s, c]]) + layout.pickup_m,
        SMALL_SIZE[2],
    )
    low, high = layout.clear_interval_m
    back, front = layout.clear_depth_m or (0.0, 0.0)
    patch = np.asarray([(front, low), (front, high), (back, high), (back, low)])
    boxes = {}
    for box in layout.obstacles:
        face = corners * box.size_m[:2] + box.offset_m + np.asarray(layout.pickup_m)
        boxes[box.landmark] = np.stack((pixels(face), pixels(face, box.size_m[2])))
    return TableProjection(table, rim, pixels(patch + layout.pickup_m), boxes)
