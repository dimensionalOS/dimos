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

"""ManipulationModule's TF on a stepped simulator's clock: one publication per reading."""

from collections.abc import Iterator
from typing import Any, cast
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

pytest.importorskip("roboplan.cartesian_planning")

from dimos.control.coordinator import ControlCoordinator
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.tf.tf import TF
from dimos.robot.manipulators.arx_x5.cameras import X5_CAMERA_TF_LINKS, x5_camera_mounts
from dimos.robot.manipulators.arx_x5.config import x5_description_missing
from dimos.simulation.robodojo.rig import robodojo_dual_x5_model_config
from dimos.simulation.robodojo.testing import RoboDojoKinematics
from dimos.utils.transform_utils import pose_to_matrix

_X5_MISSING = x5_description_missing()
pytestmark = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))

#: RoboDojo stamps step k at 1.0 + 0.04 k (seconds of the simulator's clock).
STEP_S = 0.04
#: How far from a picture's stamp perception looks a pose up.
TOLERANCE = 0.02
CAMERAS = {
    "cam_head": "head_camera_optical",
    "cam_left_wrist": "left_wrist_camera_optical",
    "cam_right_wrist": "right_wrist_camera_optical",
}


@pytest.fixture
def module(mocker: MockerFixture) -> Iterator[tuple[ManipulationModule, TF]]:
    model = robodojo_dual_x5_model_config(robot="x5").model_copy(
        update={"tf_extra_links": list(X5_CAMERA_TF_LINKS)}
    )
    module = ManipulationModule(
        model=model,
        static_transforms=x5_camera_mounts(),
        tf_per_reading=True,
        state_max_age=float("inf"),
    )
    module._control_coordinator = MagicMock(spec=ControlCoordinator)
    for port in ("coordinator_joint_state", "voxel_map", "objects"):
        setattr(cast("Any", module), port, None)
    buffer = TF(buffer_size=1e6)  # robot stamps start at 1.0, far older than now
    mocker.patch.object(module.tf, "publish", side_effect=buffer.receive_tfmessage)
    try:
        module.start()
        yield module, buffer
    finally:
        module.stop()


def _reading(step: int, q: np.ndarray, names: list[str]) -> JointState:
    return JointState(ts=1.0 + step * STEP_S, name=names, position=[float(v) for v in q])


def test_a_lookup_at_a_readings_stamp_finds_each_camera_where_it_was_at_that_step(
    module: tuple[ManipulationModule, TF], mocker: MockerFixture
) -> None:
    manipulation, buffer = module
    names = list(manipulation.config.model.joint_names)
    kinematics = RoboDojoKinematics()
    rng = np.random.default_rng(3)
    # Each step a different pose, every joint within its range.
    steps = {step: rng.uniform(0.0, 0.6, 12) for step in range(5)}
    # The simulator pauses between steps for longer than any wall-clock freshness check.
    clock = mocker.patch("time.time", return_value=1e9)
    for step, q in steps.items():
        clock.return_value += 30.0
        manipulation._on_joint_state(_reading(step, q, names))

    for step, q in steps.items():
        stamp = 1.0 + step * STEP_S
        expected = kinematics.cameras(q)
        for camera, frame in CAMERAS.items():
            found = buffer.get("world", frame, stamp, TOLERANCE)
            assert found is not None, (step, frame)
            assert found.ts == pytest.approx(stamp)
            pose = pose_to_matrix(found.to_pose())
            assert np.allclose(pose, expected[camera].world_from_optical, atol=1e-6), (step, frame)

    # The configured mounts are shared: each publication stamps its own copies.
    assert all(mount.ts == 0.0 for mount in manipulation.config.static_transforms)


def test_every_edge_of_a_reading_carries_its_stamp(
    module: tuple[ManipulationModule, TF], mocker: MockerFixture
) -> None:
    manipulation, _ = module
    published = mocker.patch.object(manipulation.tf, "publish")
    names = list(manipulation.config.model.joint_names)
    manipulation._on_joint_state(_reading(7, np.zeros(12), names))

    (message,) = published.call_args.args
    assert isinstance(message, TFMessage)
    children = {edge.child_frame_id for edge in message.transforms}
    assert {"left_link6", "right_link6", *CAMERAS.values()} <= children
    assert all(edge.ts == pytest.approx(1.0 + 7 * STEP_S) for edge in message.transforms)
