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

"""The connection publishes each picture with its CameraInfo, in robot time."""

from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest

pytest.importorskip("roboplan.cartesian_planning")

from dimos.perception.camera_view import CameraView
from dimos.robot.manipulators.arx_x5.config import x5_description_missing
from dimos.simulation.robodojo.connection import RoboDojoConnection
from dimos.simulation.robodojo.observation import CAMERA_NAMES
from dimos.simulation.robodojo.rig import CLOCK_START_S, STEP_S
from dimos.simulation.robodojo.testing import Box, FakeTaskEnv, RoboDojoKinematics

_X5_MISSING = x5_description_missing()
pytestmark = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))


@pytest.fixture
def connection(tmp_path: Any, mocker: Any) -> Iterator[RoboDojoConnection]:
    module = RoboDojoConnection(log_root=str(tmp_path))
    for name in module.outputs:
        mocker.patch.object(getattr(module, name), "publish")
    try:
        yield module
    finally:
        module.stop()


def test_each_picture_comes_with_its_camera_info_in_its_optical_frame(
    connection: RoboDojoConnection,
) -> None:
    kinematics = RoboDojoKinematics()
    env = FakeTaskEnv(kinematics, boxes=[Box((0.0, 0.05, 0.795), (0.06, 0.06, 0.06))])
    env.take_action_cnt[0] = 7
    connection._on_obs(env.get_obs())

    stamp = CLOCK_START_S + 7 * STEP_S
    cameras = kinematics.cameras(env.q)
    seen = []
    for name in CAMERA_NAMES:
        (image,) = getattr(connection, f"{name}_image").publish.call_args.args
        (info,) = getattr(connection, f"{name}_camera_info").publish.call_args.args
        assert image.ts == info.ts == pytest.approx(stamp)
        assert image.frame_id == info.frame_id == f"{name.removeprefix('cam_')}_camera_optical"
        assert (info.width, info.height) == (image.width, image.height)
        # The calibration reproduces the picture: the box's centre lands where it was drawn.
        view = CameraView(info, cameras[name].world_from_optical)
        uv, depth = view.project(np.array([[0.0, 0.05, 0.795]]))
        if depth[0] > 0 and view.in_image(uv)[0]:
            u, v = np.round(uv[0]).astype(int)
            assert tuple(image.as_numpy()[v, u]) == (255, 0, 255), name
            seen.append(name)
    assert "cam_head" in seen
    (state,) = connection.joint_state.publish.call_args.args  # type: ignore[attr-defined]
    assert state.ts == pytest.approx(stamp)
