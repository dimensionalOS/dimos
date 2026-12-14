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

"""The X5 arms' self-mask from ManipulationModule's tf draws the arms as their joints and
grippers place them."""

from collections.abc import Iterator
from typing import Any, cast
from unittest.mock import MagicMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation
import yourdfpy

pytest.importorskip("roboplan.cartesian_planning")

from dimos.control.coordinator import ControlCoordinator
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.camera_view import CameraView
from dimos.perception.localize.self_mask import LinkHulls
from dimos.protocol.tf.tf import TF
from dimos.robot.manipulators.arx_x5.cameras import x5_camera_infos, x5_camera_mounts
from dimos.robot.manipulators.arx_x5.config import (
    SIDES,
    X5_ARM_JOINTS,
    X5_FINGER_AT_ZERO,
    X5_FINGER_JOINTS,
    X5_FINGER_PER_UNIT,
    X5_JOINT_RANGES,
    x5_description_missing,
)
from dimos.robot.manipulators.arx_x5.self_mask import (
    X5_SELF_MASK_LINKS,
    x5_finger_tf_joints,
    x5_self_mask,
)
from dimos.simulation.robodojo.rig import ROBODOJO_RIG, robodojo_dual_x5_model_config

_X5_MISSING = x5_description_missing()
pytestmark = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))

STEP_S = 0.04
TOLERANCE = STEP_S / 2
GRIPPERS = [f"x5/{side}_joint7" for side in SIDES]


@pytest.fixture(scope="module")
def links() -> LinkHulls:
    return x5_self_mask().hulls()


@pytest.fixture
def module(mocker: MockerFixture) -> Iterator[tuple[ManipulationModule, TF]]:
    """ManipulationModule with the X5 blueprint's tf settings, publishing into a buffer."""
    model = robodojo_dual_x5_model_config(robot="x5").model_copy(
        update={
            "tf_extra_links": list(X5_SELF_MASK_LINKS),
            "tf_measured_joints": x5_finger_tf_joints("x5"),
        }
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
    buffer = TF(buffer_size=1e6)
    mocker.patch.object(module.tf, "publish", side_effect=buffer.receive_tfmessage)
    mocker.patch("time.time", return_value=1e9)
    module.start()
    try:
        yield module, buffer
    finally:
        module.stop()


def urdf_link_poses(q: NDArray[np.float64], grippers: dict[str, float]) -> dict[str, Any]:
    """Every link's world pose by the URDF alone: an independent forward kinematics."""
    urdf = yourdfpy.URDF.load(str(x5_self_mask().urdf), build_scene_graph=True, load_meshes=False)
    poses = {}
    xyz = {"left": ROBODOJO_RIG.left_base_xyz, "right": ROBODOJO_RIG.right_base_xyz}
    for index, side in enumerate(SIDES):
        base = np.eye(4)
        base[:3, :3] = Rotation.from_euler("z", ROBODOJO_RIG.base_yaw).as_matrix()
        base[:3, 3] = xyz[side]
        finger = X5_FINGER_AT_ZERO + X5_FINGER_PER_UNIT * grippers[side]
        cfg = {joint: float(q[6 * index + i]) for i, joint in enumerate(X5_ARM_JOINTS)}
        cfg.update({joint: finger for joint in X5_FINGER_JOINTS})
        urdf.update_cfg(cfg)
        for link in urdf.link_map:
            poses[f"{side}_{link}"] = base @ urdf.get_transform(link, urdf.base_link)
    return poses


def test_the_self_mask_links_are_every_link_with_a_visual_mesh(links: LinkHulls) -> None:
    assert sorted(X5_SELF_MASK_LINKS) == sorted(links.hulls)
    # The second finger (joint8) mimics joint7 in the model: only joint7 is measured.
    assert x5_finger_tf_joints("x5") == {
        "left_joint7": "x5/left_joint7",
        "right_joint7": "x5/right_joint7",
    }


def test_the_arms_on_tf_cover_the_pixels_their_joints_and_grippers_put_them_on(
    module: tuple[ManipulationModule, TF], links: LinkHulls
) -> None:
    manipulation, buffer = module
    names = [*manipulation.config.model.joint_names, *GRIPPERS]
    lower, upper = np.array([X5_JOINT_RANGES[joint] for joint in X5_ARM_JOINTS]).T
    rng = np.random.default_rng(7)
    readings = [(np.zeros(12), {"left": 1.0, "right": 0.0})]
    readings += [
        (rng.uniform(np.tile(lower, 2), np.tile(upper, 2)), {s: rng.uniform() for s in SIDES})
        for _ in range(3)
    ]
    infos = x5_camera_infos()
    wrist = {}
    for step, (q, grippers) in enumerate(readings):
        ts = 1.0 + step * STEP_S
        fingers = [X5_FINGER_AT_ZERO + X5_FINGER_PER_UNIT * grippers[s] for s in SIDES]
        manipulation._on_joint_state(
            JointState(ts=ts, name=names, position=[*q.tolist(), *fingers])
        )
        expected = urdf_link_poses(q, grippers)
        for cam, info in infos.items():
            pose = buffer.get(info.frame_id, "world", ts, TOLERANCE)
            assert pose is not None
            camera = CameraView.from_transform(info, pose, cam)
            drawn = links.tf_mask(camera, buffer, ts, world_frame="world", tolerance=TOLERANCE)
            truth = links.mask(camera, expected)
            iou = (drawn & truth).sum() / max((drawn | truth).sum(), 1)
            assert iou > 0.99, (step, cam, iou)
            if step == 0:
                wrist[cam] = drawn

    # The arms are alike and each wrist camera sees its own gripper the same way, but the
    # fingers follow the measured grippers: the open left one is not the closed right one.
    left, right = wrist["cam_left_wrist"], wrist["cam_right_wrist"]
    assert (left & right).sum() < 0.5 * (left | right).sum()
