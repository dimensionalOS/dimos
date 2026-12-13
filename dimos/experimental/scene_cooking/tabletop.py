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

import hashlib
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from dimos.experimental.scene_cooking.landmarks import MetricSurvey
from dimos.simulation.scenes.kitchen_living.table import TableFixture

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
) -> TableFixture:
    """Locate a level support and tote using rim corners and two visible floor contacts.

    The two floor marks give a height under the level-support assumption.
    Review the approach separately. Hidden space, mass, inside rim geometry
    and friction are not observable from these correspondences.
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
    return TableFixture(
        video_sha256=survey.video_sha256,
        survey_sha256=hashlib.sha256(raw).hexdigest(),
        table_m=(float(size[0]), float(size[1]), float(height.mean())),
        rim_envelope_m=(float(box[0]), float(box[1]), float(z)),
        pickup_m=(float(x), float(y)),
        yaw_rad=float(np.arctan2(basis[1] @ rotation[0], basis[0] @ rotation[0])),
        clear_interval_m=clear_interval_m,
        clear_depth_m=clear_depth_m,
        review=review,
        scale_sensitivity=survey.scale_sensitivity,
        landmark_sensitivity_m=max(pt.leave_one_out_m for pt in marks),
        fit_error_m=max(table_error, rim_error),
    )
