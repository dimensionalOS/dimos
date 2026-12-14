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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.perception.fiducial.registration import Correspondence, register_camera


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
