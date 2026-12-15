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

from dimos.manipulation.grasping.tote import (
    PICKUP_XY,
    SMALL_SIZE,
    DeliverySurface,
    TableFixture,
    TableObstacle,
    TransferRoles,
)
from dimos.perception.survey.landmarks import CameraView, MetricSurvey

# Starting at the left of the near edge, continue right then away from the operator.
TABLE = ("near_left", "near_right", "far_right", "far_left")
RIM = ("rim_a", "rim_b", "rim_c", "rim_d")
FLOOR = ("foot_left", "foot_right")
DELIVERY = ("delivery_a", "delivery_b", "delivery_c", "delivery_d", "landing")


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
    delivery_name: str | None = None,
    delivery_depth_m: float | None = None,
    crossing_review: str = "",
    roles: TransferRoles | None = None,
    tote_m: tuple[float, float, float] = SMALL_SIZE,
) -> TableFixture:
    """Locate a level support and tote using rim corners and two visible floor contacts.

    The two floor marks give a height under the level-support assumption.
    Review the approach separately. Hidden space, mass, inside rim geometry
    and friction are not observable from these correspondences. For each
    fixed exclusion give a top centre landmark and reviewed full extents
    in metres. Its box is aligned with the table and sits on the surface.
    For a delivery, mark a,b on the front edge from left to right and
    c,d on the back from right to left. If the rear edge is hidden, omit
    c,d and supply a separately measured usable depth from the front edge.
    In both cases mark the landing centre on the support itself.
    Give the measured outside length, width and height in metres for a
    different tote with the same rim section. The video provides a check.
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
    delivery = None
    delivery_error = 0.0
    if delivery_name is not None:
        required: tuple[str, ...] = DELIVERY
        if delivery_depth_m is not None:
            if not 0.35 <= delivery_depth_m <= 10 or set(DELIVERY[2:4]) & survey.landmarks.keys():
                raise ValueError("Use either two rear corners or a reviewed depth in metres")
            required = (*DELIVERY[:2], "landing")
        if missing := set(required) - survey.landmarks.keys():
            raise ValueError(f"Missing delivery landmarks {sorted(missing)}")
        destination = [survey.landmarks[key] for key in required]
        marks.extend(destination)
        local_points = (np.array([pt.position_m for pt in destination]) - origin) @ basis.T
        local_points += np.array([PICKUP_XY[0] - x, PICKUP_XY[1] - y, height.mean()])
        corners = local_points[:-1]
        if delivery_depth_m is not None:
            corners = np.vstack((corners, np.add(corners[::-1], [0.0, delivery_depth_m, 0.0])))
        # A horizontal, axis-aligned rectangle is the collision model. Reject
        # a rotated/tilted surface instead of expanding a box around it.
        center = corners.mean(axis=0)
        signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
        extent = (signs * (corners[:, :2] - center[:2])).mean(axis=0)
        fitted = np.tile(center, (4, 1))
        fitted[:, :2] += signs * extent
        delivery_error = max(
            float(np.linalg.norm(corners - fitted, axis=1).max()),
            abs(float(local_points[-1, 2] - center[2])),
        )
        if delivery_error > 0.015 or min(extent) <= 0:
            raise ValueError("Review delivery corners, level, orientation and landing height")
        delivery = DeliverySurface(
            name=delivery_name,
            x_m=(center[0] - extent[0], center[0] + extent[0]),
            y_m=(center[1] - extent[1], center[1] + extent[1]),
            height_m=float(center[2]),
            landing_xy_m=(float(local_points[-1, 0]), float(local_points[-1, 1])),
            rear_edge="observed" if delivery_depth_m is None else "reviewed_bound",
            review=crossing_review,
        )
    elif (
        crossing_review
        or delivery_depth_m is not None
        or set(DELIVERY).intersection(survey.landmarks)
    ):
        raise ValueError("Specify delivery_name and review the route to include this surface")
    obstacles = []
    for key, extent in sorted((obstacles_m or {}).items()):
        if key in names + DELIVERY or key not in survey.landmarks:
            raise ValueError(f"{key} needs a separate obstacle landmark")
        landmark = survey.landmarks[key]
        marks.append(landmark)
        ox, oy, oz = (landmark.position_m - origin) @ basis.T
        obstacle = TableObstacle(landmark=key, offset_m=(ox - x, oy - y), size_m=extent)
        if not 0 < oz <= obstacle.size_m[2]:
            raise ValueError(f"{key} top must be above the surface and inside its reviewed box")
        obstacles.append(obstacle)
    return TableFixture(
        roles=roles,
        video_sha256=survey.video_sha256,
        survey_sha256=hashlib.sha256(raw).hexdigest(),
        table_m=(float(size[0]), float(size[1]), float(height.mean())),
        rim_envelope_m=(float(box[0]), float(box[1]), float(z)),
        tote_m=tote_m,
        pickup_m=(float(x), float(y)),
        yaw_rad=float(np.arctan2(basis[1] @ rotation[0], basis[0] @ rotation[0])),
        clear_interval_m=clear_interval_m,
        clear_depth_m=clear_depth_m,
        obstacles=tuple(obstacles),
        delivery=delivery,
        review=review,
        scale_sensitivity=survey.scale_sensitivity,
        landmark_sensitivity_m=max(pt.leave_one_out_m for pt in marks),
        fit_error_m=max(table_error, rim_error, delivery_error),
    )


@dataclass(frozen=True)
class TableProjection:
    """Image pixels for the proxy geometry. Each box has bottom and top faces."""

    table: NDArray[np.float64]
    rim: NDArray[np.float64]
    patch: NDArray[np.float64]
    obstacles: dict[str, NDArray[np.float64]]
    delivery: NDArray[np.float64] | None = None
    landing: NDArray[np.float64] | None = None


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

    def unscaled(xy: NDArray[np.float64], height: float) -> NDArray[np.float64]:
        world = centre + xy @ basis[:2] + height * basis[2]
        return np.asarray(world / survey.metres_per_unit, dtype=np.float64)

    def pixels(xy: NDArray[np.float64], height: float = 0.0) -> NDArray[np.float64]:
        return np.stack([camera.project(p) for p in unscaled(xy, height)])

    def visible(xy: NDArray[np.float64], height: float) -> NDArray[np.float64] | None:
        # A pickup inspection may face away from the destination. Never
        # project an edge through the eye plane or draw it mirrored.
        points = unscaled(xy, height)
        depth = (points - camera.center) @ np.asarray(camera.camera_from_world)[2]
        if np.any(depth <= 0):
            return None
        projected = np.stack([camera.project(p) for p in points])
        if (projected.max(axis=0) < 0).any() or (
            projected.min(axis=0) >= [camera.width, camera.height]
        ).any():
            return None
        return projected

    corners = np.array([[1, -1], [1, 1], [-1, 1], [-1, -1]], dtype=np.float64) * 0.5
    table = pixels(corners * layout.table_m[:2])
    c, s = np.cos(layout.yaw_rad), np.sin(layout.yaw_rad)
    rim = pixels(
        (corners * layout.tote_m[:2]) @ np.array([[c, s], [-s, c]]) + layout.pickup_m,
        layout.tote_m[2],
    )
    low, high = layout.clear_interval_m
    back, front = layout.clear_depth_m or (0.0, 0.0)
    patch = np.asarray([(front, low), (front, high), (back, high), (back, low)])
    boxes = {}
    for box in layout.obstacles:
        face = corners * box.size_m[:2] + box.offset_m + np.asarray(layout.pickup_m)
        boxes[box.landmark] = np.stack((pixels(face), pixels(face, box.size_m[2])))
    worktop = landing = None
    if layout.delivery:
        destination = layout.delivery
        offset = np.asarray(layout.pickup_m) - PICKUP_XY
        elevation = destination.height_m - layout.table_m[2]
        xs, ys = destination.x_m, destination.y_m
        bounds = np.array([(xs[0], ys[0]), (xs[1], ys[0]), (xs[1], ys[1]), (xs[0], ys[1])])
        worktop = visible(bounds + offset, elevation)
        landing = visible(
            corners * layout.tote_m[1::-1] + destination.landing_xy_m + offset, elevation
        )
    return TableProjection(table, rim, pixels(patch + layout.pickup_m), boxes, worktop, landing)


def table_frame(
    survey: MetricSurvey, layout: TableFixture
) -> dict[str, tuple[float, float, float]]:
    """Use the exact axes and origin of fit_table to express every point in task metres."""
    top = np.asarray([survey.landmarks[key].position_m for key in TABLE])
    _, basis, _ = _rectangle(top)
    origin = top.mean(axis=0)
    return {
        name: tuple((np.asarray(point.position_m) - origin) @ basis.T + layout.top_center)
        for name, point in survey.landmarks.items()
    }
