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

"""URDF encoder FK must agree with the compiled simulated body frames."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
pytest.importorskip("holosoma_inference")

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES
from dimos.control.holosoma.preflight import check_robot_description
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySimConfig
from dimos.robot.unitree.g1.keypoint_kinematics import KeypointKinematics
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.utils.usd_utils.layers import usd_under_namespace

pytestmark = pytest.mark.self_hosted


def test_offline_preflight_loads_the_installed_robot_descriptions():
    assert check_robot_description() > 0


def test_encoder_keypoints_match_compiled_dex_plant_in_world_frame():
    robot = G1Dex1BodySimConfig(plant="model15").usd
    world = UsdModel.from_layer(
        usd_under_namespace(robot.usd, "robot", robot.asset_root), source_path=robot.source_path
    )
    backend = MujocoBackend(world, [SimulatedRobot("robot", robot, free=True)])
    try:
        model, data = backend.model, backend.data
        root = model.body("robot/pelvis").id
        adr = model.jnt_qposadr[model.body_jntadr[root]]
        joint_ids = [model.joint(f"robot/{name}").id for name in JOINT_NAMES]
        body_ids = [model.body(f"robot/{name}").id for name in KEYPOINT_NAMES]
        fk = KeypointKinematics()
        for seed in range(3):
            rng = np.random.default_rng(seed)
            q = rng.uniform(-0.2, 0.2, 29)
            data.qpos[model.jnt_qposadr[joint_ids]] = q
            data.qpos[adr : adr + 3] = [1.2, -0.8, 0.75]
            data.qpos[adr + 3 : adr + 7] = Rotation.from_euler("xyz", [0.1, -0.15, 0.7]).as_quat(
                scalar_first=True
            )
            mujoco.mj_forward(model, data)
            points = fk.world(q, data.xpos[root].copy(), data.xquat[root].copy())
            np.testing.assert_allclose(points.positions, data.xpos[body_ids], atol=2e-6)
            error = Rotation.from_quat(
                points.orientations, scalar_first=True
            ).inv() * Rotation.from_quat(data.xquat[body_ids], scalar_first=True)
            np.testing.assert_allclose(error.magnitude(), 0, atol=2e-6)
    finally:
        backend.close()
