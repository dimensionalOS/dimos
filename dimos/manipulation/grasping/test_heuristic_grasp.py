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

from collections.abc import Iterator
import math

import numpy as np
import pytest

from dimos.manipulation.grasping.grasp_gen_spec import GraspGenSpec
from dimos.manipulation.grasping.heuristic_grasp import HeuristicGraspModule
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.spec.utils import spec_annotation_compliance


def _cloud(
    points: np.ndarray, *, frame_id: str = "world", timestamp: float | None = 1.0
) -> PointCloud2:
    return PointCloud2.from_numpy(points.astype(np.float32), frame_id=frame_id, timestamp=timestamp)


@pytest.fixture
def module() -> Iterator[HeuristicGraspModule]:
    instance = HeuristicGraspModule()
    yield instance
    instance.stop()


def test_heuristic_grasp_implements_grasp_provider_spec(module: HeuristicGraspModule) -> None:
    assert spec_annotation_compliance(module, GraspGenSpec)


def test_heuristic_grasp_proposes_centered_top_down_pose(module: HeuristicGraspModule) -> None:
    proposals = module.propose_grasps(
        _cloud(
            np.asarray(
                [
                    [-0.10, -0.02, 0.10],
                    [-0.10, 0.02, 0.10],
                    [0.10, -0.02, 0.20],
                    [0.10, 0.02, 0.20],
                ]
            )
        )
    )

    assert len(proposals.candidates) == 1
    assert proposals.header.frame_id == "world"
    assert proposals.header.timestamp == pytest.approx(1.0)
    pose = proposals.candidates[0].pose
    assert pose.position.x == pytest.approx(0.0, abs=1e-6)
    assert pose.position.y == pytest.approx(0.0, abs=1e-6)
    assert pose.position.z == pytest.approx(0.15)
    approach = pose.orientation.rotate_vector(Vector3(0.0, 0.0, 1.0))
    assert approach.z == pytest.approx(-1.0)
    assert proposals.candidates[0].score == pytest.approx(1.0)


def test_heuristic_grasp_aligns_jaw_axis_with_narrow_axis(module: HeuristicGraspModule) -> None:
    proposals = module.propose_grasps(
        _cloud(
            np.asarray(
                [
                    [-0.02, -0.10, 0.10],
                    [0.02, -0.10, 0.10],
                    [-0.02, 0.10, 0.20],
                    [0.02, 0.10, 0.20],
                ]
            )
        )
    )

    jaw_axis = proposals.candidates[0].pose.orientation.rotate_vector(Vector3(0.0, 1.0, 0.0))
    assert abs(jaw_axis.x) == pytest.approx(1.0)
    assert jaw_axis.y == pytest.approx(0.0, abs=1e-6)
    assert jaw_axis.z == pytest.approx(0.0, abs=1e-6)


def test_heuristic_grasp_canonicalizes_pca_eigenvector_sign(
    module: HeuristicGraspModule, monkeypatch: pytest.MonkeyPatch
) -> None:
    values = np.asarray([1.0, 4.0])
    same_axis = np.asarray([[1.0, 0.0], [0.0, 1.0]])
    opposite_axis = np.asarray([[-1.0, 0.0], [0.0, 1.0]])

    monkeypatch.setattr(np.linalg, "eigh", lambda _: (values, same_axis))
    positive_yaw = module._narrow_axis_yaw(np.zeros((3, 2), dtype=np.float32))
    monkeypatch.setattr(np.linalg, "eigh", lambda _: (values, opposite_axis))
    negative_yaw = module._narrow_axis_yaw(np.zeros((3, 2), dtype=np.float32))

    assert negative_yaw == pytest.approx(positive_yaw)


@pytest.mark.parametrize(
    "points, frame_id, timestamp, error",
    [
        (
            np.asarray([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]]),
            "world",
            1.0,
            "at least three",
        ),
        (np.asarray([[0.0, 0.0, math.nan]] * 3), "world", 1.0, "finite"),
        (np.zeros((3, 3)), "", 1.0, "frame_id"),
        (np.zeros((3, 3)), "world", None, "timestamp"),
        (np.zeros((3, 3)), "world", math.nan, "finite timestamp"),
        (np.zeros((3, 3)), "world", math.inf, "finite timestamp"),
    ],
)
def test_heuristic_grasp_rejects_invalid_pointclouds(
    module: HeuristicGraspModule,
    points: np.ndarray,
    frame_id: str,
    timestamp: float | None,
    error: str,
) -> None:
    with pytest.raises(ValueError, match=error):
        module.propose_grasps(_cloud(points, frame_id=frame_id, timestamp=timestamp))


@pytest.mark.parametrize(
    "height, tip_z",
    [
        (0.052, 0.126 - 0.0167),  # the closed pads at mid-height
        (0.020, 0.10 + 0.005 + 0.0031),  # raised: fingertips 5 mm above the low end
        (0.100, 0.20 + 0.005 - 0.0499),  # raised: palm 5 mm above the top
    ],
)
def test_heuristic_grasp_aims_the_finger_pads(height: float, tip_z: float) -> None:
    module = HeuristicGraspModule(
        pad_behind_tcp=0.0167, fingertip_reach=0.0031, palm_behind_tcp=0.0499
    )
    points = np.asarray(
        [
            [-0.1, -0.02, 0.1],
            [-0.1, 0.02, 0.1],
            [0.1, -0.02, 0.1 + height],
            [0.1, 0.02, 0.1 + height],
        ]
    )

    proposals = module.propose_grasps(_cloud(points))

    assert proposals.candidates[0].pose.position.z == pytest.approx(tip_z)
    module.stop()


@pytest.mark.parametrize("spread", [0.0, 0.001, 0.004])
def test_top_face_cloud_gets_a_grasp_with_pads_on_the_visible_surface(
    module: HeuristicGraspModule,
    spread: float,
) -> None:
    module.config.pad_behind_tcp = 0.0167
    module.config.fingertip_reach = 0.0031
    module.config.palm_behind_tcp = 0.0499
    points = np.asarray(
        [[0.38, 0.08, 0.16], [0.42, 0.08, 0.16], [0.38, 0.12, 0.16], [0.42, 0.12, 0.16]]
    )
    points[:2, 2] -= spread

    proposals = module.propose_grasps(_cloud(points))

    assert [candidate.pose.position.z for candidate in proposals.candidates] == pytest.approx(
        [0.1433 - spread / 2.0]
    )


def _box(x_size: float, y_size: float) -> PointCloud2:
    """The top of a box centred at (0.4, 0), 5 cm up."""
    xs, ys = np.meshgrid(
        np.linspace(-x_size / 2, x_size / 2, 15), np.linspace(-y_size / 2, y_size / 2, 15)
    )
    points = np.stack([0.4 + xs.ravel(), ys.ravel(), np.full(xs.size, 0.05)], axis=1)
    return PointCloud2.from_numpy(points.astype(np.float32), frame_id="world", timestamp=1.0)


def test_a_grasp_says_how_wide_the_object_is_between_the_pads() -> None:
    gripper = HeuristicGraspModule(max_opening=0.085)
    try:
        fits = gripper.propose_grasps_for(_box(0.2, 0.06))
        too_wide = gripper.propose_grasps_for(_box(0.2, 0.15))
    finally:
        gripper.stop()

    assert fits["object_width"] == pytest.approx(0.06, abs=0.005)
    assert "warning" not in fits
    assert too_wide["object_width"] == pytest.approx(0.15, abs=0.01)
    assert "0.085 m" in too_wide["warning"]
    # The grasp is still given: the cloud may show more than the object.
    assert len(too_wide["grasps"]) == 1


def _box_seen_from_one_side(thickness: float = 0.06) -> np.ndarray:
    """A standing box 0.16 m long, ``thickness`` deep and 0.20 m tall, as a camera in
    front of it and above sees it: the face at y = 0 and the top, which reaches back
    to y = -thickness."""
    xs = np.linspace(-0.08, 0.08, 33)
    face = np.asarray([[x, 0.0, z] for x in xs for z in np.linspace(0.0, 0.20, 41)])
    top = np.asarray([[x, y, 0.20] for x in xs for y in np.linspace(-thickness, 0.0, 7)])
    return np.vstack([face, top])


def test_a_grasp_on_a_box_seen_from_one_side_is_centred_on_its_top(
    module: HeuristicGraspModule,
) -> None:
    points = _box_seen_from_one_side()

    pose = module.propose_grasps(_cloud(points)).candidates[0].pose
    proposed = module.propose_grasps_for(_cloud(points))

    # Most points are on the face at y = 0; the box's middle is 0.03 m behind it.
    assert pose.position.y == pytest.approx(-0.03, abs=0.003)
    assert pose.position.x == pytest.approx(0.0, abs=0.003)
    assert proposed["object_width"] == pytest.approx(0.06, abs=0.005)


def test_a_top_that_slopes_does_not_move_the_grasp_along_the_object(
    module: HeuristicGraspModule,
) -> None:
    # A ridge 0.20 m long and 0.04 m wide that rises from 0.05 m to 0.15 m along x:
    # only its high end is within reach of the top.
    points = np.asarray(
        [
            [x, y, 0.10 + 0.5 * x]
            for x in np.linspace(-0.10, 0.10, 41)
            for y in np.linspace(-0.02, 0.02, 9)
        ]
    )

    pose = module.propose_grasps(_cloud(points)).candidates[0].pose

    assert pose.position.x == pytest.approx(0.0, abs=0.003)
    assert pose.position.y == pytest.approx(0.0, abs=0.003)
