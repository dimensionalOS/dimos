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


"""Metric camera registration must not consume the check landmarks."""

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics, Correspondence, register_camera
from dimos.perception.fiducial.rgbd import DepthFiducials


def test_blurred_small_tag_refits_ink_edges_without_accepting_bad_depth() -> None:
    # A shallow angle and subpixel shift can give a correct code on a
    # 25 px inner contour even though the outer black square spans 28 px.
    camera = CameraIntrinsics(width=96, height=96, fx=700, fy=700, cx=47.5, cy=47.5)
    world = Transform.from_matrix(np.eye(4), frame_id="world", child_frame_id="optical")
    detector = DepthFiducials(camera.info("optical"), world, 0.08)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    tag = cv2.aruco.generateImageMarker(dictionary, 8, 168)
    printout = np.pad(tag, 22, constant_values=255)
    affine = cv2.getRotationMatrix2D((105.5, 105.5), 1.3, 28 / 168)
    affine[:, 2] = affine[:, 2] + np.array([47.7 - 105.5, 47.5 - 105.5])
    pixels = cv2.warpAffine(printout, affine, (96, 96), borderValue=48)
    color = Image.from_numpy(cv2.GaussianBlur(pixels, (5, 5), 1.2), ImageFormat.GRAY, "optical", 10)

    def depth(z: float) -> Image:
        return Image.from_numpy(np.full((96, 96), z, np.float32), ImageFormat.DEPTH, "optical", 10)

    observed = detector.measure(color, depth(2.0))
    assert set(observed) == {8}
    assert observed[8].position_m == pytest.approx((0, 0, 2), abs=0.003)
    for z in (0.0, 1.2, 3.0):
        assert not detector.measure(color, depth(z))


def _board(bias: float = 0.013) -> tuple[Correspondence, ...]:
    transform = Rotation.from_euler("xyz", (2.75, 0.2, 0.45))
    origin = np.array([1.3, -1.7, 2.1])
    points = np.array(
        [
            [-0.5, -0.6, 2.0],
            [-0.45, 0.3, 1.9],
            [0.65, 0.8, 1.5],
            [0.5, -0.5, 2.6],
            [-0.2, -0.2, 2.5],
            [0.6, -0.1, 1.8],
        ]
    )
    return tuple(
        Correspondence(
            optical_m=tuple(p * (1 + bias / p[2])), world_m=tuple(transform.apply(p) + origin)
        )
        for p in points
    )


def test_survey_recovers_tilt_and_axial_bias_after_validation_point_moves() -> None:
    board = _board()
    invalidated = board[-1].model_copy(
        update={"world_m": tuple(np.add(board[-1].world_m, (0, 0, 0.08)))}
    )
    fit = register_camera(
        board[:4], (board[-2], invalidated), frame_id="lab", optical_frame="external"
    )
    assert fit.camera.origin_m == pytest.approx((1.3, -1.7, 2.1), abs=1e-6)
    assert fit.camera.depth_bias_m == pytest.approx(0.013, abs=1e-6)
    assert fit.fit_rms_m < 1e-6
    assert fit.validation_errors_m == pytest.approx((0, 0.08), abs=1e-6)
    assert fit.camera.transform().child_frame_id == "external"


@pytest.mark.parametrize("degenerate", ["world_m", "optical_m"])
def test_collinear_points_are_unobservable(degenerate: str) -> None:
    board = _board()
    line = tuple(
        p.model_copy(update={degenerate: (i * 0.25, 1.0, 1.0)}) for i, p in enumerate(board)
    )
    with pytest.raises(ValueError, match="two axes"):
        register_camera(line[:4], line[4:], frame_id="lab", optical_frame="camera")


def test_independent_board_marks_and_unclipped_offsets_required() -> None:
    board = _board(-0.063)
    with pytest.raises(ValueError, match="distinct"):
        register_camera(board[:4], board[3:], frame_id="lab", optical_frame="camera")
    with pytest.raises(ValueError, match="limit"):
        register_camera(board[:4], board[4:], frame_id="lab", optical_frame="camera")
