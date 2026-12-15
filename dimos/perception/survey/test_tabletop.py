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

"""Check a metric scene without loading COLMAP or a simulator."""

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.utils import load_premap, map_cloud_stream
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.survey.landmarks import CameraView, Landmark, MetricSurvey
from dimos.perception.survey.registration import MapReview, register_survey, registered_cloud
from dimos.perception.survey.tabletop import (
    DELIVERY,
    RIM,
    TABLE,
    fit_table,
    project_fixture,
)
from dimos.simulation.scenes.kitchen_living.table import TableFixture


@pytest.fixture
def fitted(tmp_path: Path) -> TableFixture:
    points = {}
    for names, x, y, depth, width, z in [
        (TABLE, 0.0, 0.0, 1.4, 0.8, 0.708),
        (RIM, 0.41, 0.1, 0.3, 0.2, 0.858),
    ]:
        corners = np.array([[1, -1], [1, 1], [-1, 1], [-1, -1]]) * [depth / 2, width / 2] + [x, y]
        points.update({key: [a, b, z] for key, (a, b) in zip(names, corners, strict=True)})
    points.update(foot_left=[0.6, -0.3, 0], foot_right=[0.6, 0.3, 0])
    points["mug"] = [0.11, -0.26, 0.808]
    rotation = Rotation.from_euler("zyx", [0.4, 0.8, -1.2])
    marks = {
        key: Landmark(
            position_m=(rotation.apply(p) + np.array([4.0, 3.0, -2.0])).tolist(),
            max_reprojection_px=1,
            max_parallax_deg=36,
            leave_one_out_m=0.002,
        )
        for key, p in points.items()
    }
    snapshot = MetricSurvey(
        camera_sha256="c" * 64,
        review_sha256="a" * 64,
        video_sha256="b" * 64,
        metres_per_unit=1,
        scale_sensitivity=0.01,
        reference_errors_m=(0.001,),
        landmarks=marks,
    )
    path = tmp_path / "survey.json"
    path.write_text(snapshot.model_dump_json())
    return fit_table(
        path, clear_interval_m=(-0.15, 0.04), review="Clear front edge and approach checked"
    )


def test_reviewed_size_and_reconstructed_envelope_are_independent(
    fitted: TableFixture, tmp_path: Path
) -> None:
    def measured(size: tuple[float, float, float]) -> TableFixture:
        return fit_table(
            tmp_path / "survey.json",
            clear_interval_m=(-0.1, 0),
            review="Measured both rims and swept the pickup",
            tote_m=size,
        )

    layout = measured((0.31, 0.21, 0.154))
    assert layout.tote_m == (0.31, 0.21, 0.154)
    assert layout.rim_envelope_m == fitted.rim_envelope_m
    assert TableFixture.model_validate_json(layout.model_dump_json()) == layout
    assert "tote_m" not in fitted.model_dump()
    with pytest.raises(ValueError, match="reconstructed"):
        measured((0.35, 0.21, 0.15))


def test_second_surface_and_landing_follow_the_reviewed_pickup_frame(
    fitted: TableFixture, tmp_path: Path
) -> None:
    path = tmp_path / "survey.json"
    survey = MetricSurvey.model_validate_json(path.read_bytes())
    rotation = Rotation.from_euler("zyx", [0.4, 0.8, -1.2])
    corners = [
        (-0.4, 2.3, 0.9),
        (0.8, 2.3, 0.9),
        (0.8, 2.9, 0.9),
        (-0.4, 2.9, 0.9),
        (0.1, 2.6, 0.9),
    ]
    for key, corner in zip(DELIVERY, corners, strict=True):
        survey.landmarks[key] = survey.landmarks["rim_a"].model_copy(
            update={"position_m": np.add(rotation.apply(corner), [4, 3, -2]).tolist()}
        )
    path.write_text(survey.model_dump_json())
    layout = fit_table(
        path,
        clear_interval_m=(-0.1, 0),
        review="Aisle inspected",
        delivery_name="Receiving bench",
        crossing_review="Reviewed between both tables",
    )
    assert layout.delivery is not None
    # 3 cm longer leaves less than the reviewed 40 mm margin here.
    near_edge = {**layout.delivery.model_dump(), "landing_xy_m": (-0.78, 2.48)}
    with pytest.raises(ValueError, match="clear space"):
        TableFixture.model_validate(
            {
                **layout.model_dump(),
                "delivery": near_edge,
                "rim_envelope_m": (0.33, 0.20, 0.15),
                "tote_m": (0.33, 0.20, 0.15),
            }
        )
    assert layout.delivery.goal == pytest.approx((-0.78, 2.58, 0.90))
    assert layout.support(layout.delivery.goal) == layout.delivery.surface
    assert layout.support((-0.45, 1.0, 0.9)) is None
    assert layout.support((-0.47, 0.08, 0.708)) == fitted.surface
    invalid = layout.delivery.model_dump() | {"landing_xy_m": (-0.78, 3.2)}
    with pytest.raises(ValueError, match="clear space"):
        TableFixture.model_validate(layout.model_dump() | {"delivery": invalid})

    def from_edge(depth: float) -> TableFixture:
        return fit_table(
            path,
            clear_interval_m=(-0.1, 0),
            review="Aisle inspected",
            delivery_name="Receiving bench",
            crossing_review="Reviewed between both tables",
            delivery_depth_m=depth,
        )

    with pytest.raises(ValueError, match="either two rear"):
        from_edge(0.6)
    for key in ("delivery_c", "delivery_d"):
        del survey.landmarks[key]
    path.write_text(survey.model_dump_json())
    reviewed = from_edge(0.6).delivery
    assert reviewed is not None
    assert reviewed.reviewed_depth_m == pytest.approx(0.6)
    assert reviewed.goal == pytest.approx(layout.delivery.goal)
    assert reviewed.y_m == pytest.approx(layout.delivery.y_m)
    with pytest.raises(ValueError, match="clear space"):
        from_edge(0.36)


def test_arbitrary_camera_world_fits_the_same_table_and_tote(fitted: TableFixture) -> None:
    np.testing.assert_allclose(fitted.table_m, [1.4, 0.8, 0.708])
    np.testing.assert_allclose(fitted.rim_envelope_m, [0.30, 0.20, 0.15])
    np.testing.assert_allclose(fitted.pickup_m, [0.41, 0.10])
    np.testing.assert_allclose(fitted.top_center, [-0.88, -0.02, 0.708])
    assert abs(fitted.yaw_rad) < 1e-8


@pytest.mark.parametrize(
    ("field", "bad"),
    [
        ("scale_sensitivity", 0.035),
        ("landmark_sensitivity_m", 0.02),
        ("fit_error_m", 0.02),
        ("clear_interval_m", (0.05, 0.12)),
        ("clear_depth_m", (0.01, 0.08)),
        ("clear_depth_m", (-0.06, 0.13)),
        ("clear_depth_m", (-1.0, 0.04)),
        ("clear_interval_m", (-0.15, 0.27)),
        ("rim_envelope_m", (0.35, 0.25, 0.15)),
        ("pickup_m", (0.63, 0.02)),
    ],
)
def test_refuse_an_uncertain_or_overhanging_fixture(
    fitted: TableFixture, field: str, bad: float | tuple[float, ...]
) -> None:
    with pytest.raises(ValueError):
        TableFixture.model_validate({**fitted.model_dump(), field: bad})


def test_only_explicit_review_can_extend_the_original_strip(fitted: TableFixture) -> None:
    assert fitted.destination(right_m=-0.145) == pytest.approx((-0.47, -0.065, 0.708))
    with pytest.raises(ValueError, match="outside"):
        fitted.destination(outward_m=0.01, right_m=-0.145)
    patch = TableFixture.model_validate({**fitted.model_dump(), "clear_depth_m": (-0.04, 0.05)})
    assert patch.destination(outward_m=0.05, right_m=-0.145) == pytest.approx(
        (-0.42, -0.065, 0.708)
    )
    assert patch.destination(outward_m=-0.04, right_m=0.04) == pytest.approx((-0.51, 0.12, 0.708))
    with pytest.raises(ValueError, match="outside"):
        patch.destination(outward_m=-0.041)


def test_image_projects_the_proxy_not_the_marks(fitted: TableFixture, tmp_path: Path) -> None:
    survey = MetricSurvey.model_validate_json((tmp_path / "survey.json").read_bytes())
    # Point an overhead camera down at the table from 2 m away, in this
    # fixture's rotated and translated SfM coordinates. 1 model unit = 50 cm.
    survey = survey.model_copy(update={"metres_per_unit": 0.5})
    world = Rotation.from_euler("zyx", [0.4, 0.8, -1.2])
    position = world.apply([0.0, 0.0, 2.708]) + np.array([4.0, 3.0, -2.0])
    optical = Rotation.from_euler("x", np.pi) * world.inv()
    camera = CameraView.model_validate(
        {
            "center": (2 * position).tolist(),
            "camera_from_world": optical.as_matrix().tolist(),
            "intrinsics": [500, 320, 240, 0],
            "width": 640,
            "height": 480,
        }
    )
    projection = project_fixture(survey, fitted, camera)
    table, rim, strip = projection.table, projection.rim, projection.patch
    np.testing.assert_allclose(table, [[495, 340], [495, 140], [145, 140], [145, 340]])
    np.testing.assert_allclose(rim[0], [320 + 500 * 0.56 / 1.85, 240])
    np.testing.assert_allclose(strip[0], [422.5, 252.5])
    np.testing.assert_allclose(strip[[0, 1]], strip[[3, 2]])
    changed = fitted.model_copy(update={"yaw_rad": np.pi / 2, "clear_depth_m": (-0.05, 0.03)})
    turned = project_fixture(survey, changed, camera)
    rotated, patch = turned.rim, turned.patch
    np.testing.assert_allclose(rotated[0], [320 + 500 * 0.51 / 1.85, 240 - 500 * 0.25 / 1.85])
    np.testing.assert_allclose(patch[:, 0], [430, 430, 410, 410])
    assert "obstacles" not in fitted.model_dump()
    sizes = {"mug": (0.18, 0.12, 0.12)}
    fixed = fit_table(
        tmp_path / "survey.json",
        clear_interval_m=(-0.15, 0),
        review=fitted.review,
        obstacles_m=sizes,
    )
    assert fixed.obstacles[0].offset_m == pytest.approx((-0.30, -0.36))
    assert fixed.obstacles[0].xy == pytest.approx((-0.77, -0.28))
    faces = project_fixture(survey, fixed, camera).obstacles["mug"]
    np.testing.assert_allclose(faces[0, 0], [370, 320])
    np.testing.assert_allclose(faces[1, 0], [320 + 100 / 1.88, 240 + 160 / 1.88])
    with pytest.raises(ValueError, match="behind"):
        camera.project(2 * position + world.apply([0, 0, 1]))


@pytest.mark.parametrize(
    ("name", "extent", "reason"),
    [
        ("missing", (0.1, 0.1, 0.2), "separate"),
        ("rim_b", (0.1, 0.1, 0.2), "separate"),
        ("mug", (0.1, 0.1, 0.05), "above the surface"),
        ("mug", (0.2, 0.5, 0.12), "outside the tabletop"),
        ("mug", (0.2, 0.1, float("inf")), "finite"),
    ],
)
def test_review_cannot_assign_arbitrary_or_incomplete_boxes(
    fitted: TableFixture, tmp_path: Path, name: str, extent: tuple[float, float, float], reason: str
) -> None:
    with pytest.raises(ValueError, match=reason):
        fit_table(
            tmp_path / "survey.json",
            clear_interval_m=(-0.15, 0),
            review=fitted.review,
            obstacles_m={name: extent},
        )


def test_navigation_survey_uses_only_fit_points_and_keeps_map_time(
    fitted: TableFixture, tmp_path: Path
) -> None:
    survey = tmp_path / "survey.json"
    measured = MetricSurvey.model_validate_json(survey.read_bytes())
    measured = measured.model_copy(update={"check_errors_m": (0.001,)})
    survey.write_text(measured.model_dump_json())
    layout = fit_table(survey, clear_interval_m=(-0.15, 0.04), review=fitted.review)
    fixture = tmp_path / "layout.json"
    fixture.write_text(layout.model_dump_json())
    source = tmp_path / "scan.db"
    # Synthetic map is unrelated to the arbitrary camera frame in fitted.
    top = np.asarray(layout.top_center)
    points = (
        np.array(
            [
                [0.7, -0.4, 0],
                [0.7, 0.4, 0],
                [-0.7, 0.4, 0],
                [-0.7, -0.4, 0],
                [0.6, -0.3, -0.708],
                [0.6, 0.3, -0.708],
            ]
        )
        + top
    )
    robot = Rotation.from_euler("z", 1.22).apply(points) + np.array([8, -2, 1])
    with SqliteStore(path=source) as store:
        store.stream(map_cloud_stream("room", slashed=False), PointCloud2).append(
            PointCloud2.from_numpy(robot.astype(np.float32), frame_id="lidar_map", timestamp=12.0),
            ts=12.0,
        )
    check = {"foot_left": tuple(robot[4]), "foot_right": tuple(robot[5])}
    review = MapReview(
        frame_id="lidar_map",
        fit=dict(zip(TABLE, robot[:4], strict=True)),
        check=check,
        max_error_m=0.015,
        max_pick_distance_m=0.04,
    )
    target = tmp_path / "registered"
    result = register_survey(source, survey, fixture, review, target)
    cloud = load_premap(str(target / "map.db"))
    assert cloud.frame_id == "map" and cloud.ts == 12.0
    np.testing.assert_allclose(cloud.points_f32(), points, atol=1e-6)
    assert result.yaw_rad == pytest.approx(-1.22)
    current = TableFixture.model_validate_json(fixture.read_bytes())
    assert registered_cloud(target, current).ts == 12.0
    with pytest.raises(ValueError, match="another survey"):
        registered_cloud(target, current.model_copy(update={"survey_sha256": "b" * 64}))
    with pytest.raises(ValueError, match="layout changed"):
        registered_cloud(target, current.model_copy(update={"yaw_rad": current.yaw_rad + 0.1}))
    with SqliteStore(path=target / "map.db") as store:
        store.stream(map_cloud_stream("survey", slashed=False), PointCloud2).append(
            PointCloud2.from_numpy(robot.astype(np.float32), frame_id="map", timestamp=13.0),
            ts=13.0,
        )
    with pytest.raises(ValueError, match="differs"):
        registered_cloud(target, current)
    with pytest.raises(ValueError, match="Check point foot_left"):
        register_survey(
            source,
            survey,
            fixture,
            review.model_copy(
                update={"check": {**check, "foot_left": tuple(robot[4] + [0, 0, 0.025])}}
            ),
            tmp_path / "rejected",
        )
    assert not (tmp_path / "rejected").exists()
    with pytest.raises(ValueError, match="Movable"):
        MapReview.model_validate(
            {
                **review.model_dump(),
                "check": {"foot_left": check["foot_left"], "rim_a": check["foot_right"]},
            }
        )
    with pytest.raises(ValueError, match="does not belong"):
        fixture.write_text(fitted.model_dump_json())
        register_survey(source, survey, fixture, review, tmp_path / "another")
