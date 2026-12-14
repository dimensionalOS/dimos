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

"""Exercise the real sim2 MuJoCo compiler and mechanical finger coupling."""

import mujoco
import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from pxr import Sdf, Usd, UsdPhysics

from dimos.hardware.end_effectors.unitree.dex1.model import DEX1_USD
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


@pytest.fixture
def gripper():
    layer = layer_from(
        load_pxr(),
        usd_under_namespace(DEX1_USD.usd, "hand", DEX1_USD.asset_root),
        "test fixture",
        DEX1_USD.asset_root,
    )
    stage = Usd.Stage.Open(layer)
    fixture = UsdPhysics.FixedJoint.Define(stage, "/hand/fixture")
    fixture.CreateBody1Rel().SetTargets([Sdf.Path("/hand/dex1/base")])
    world = UsdModel.from_layer(layer.ExportToString(), source_path=DEX1_USD.source_path)
    backend = MujocoBackend(world, [SimulatedRobot("hand", DEX1_USD, free=False)])
    try:
        yield backend
    finally:
        backend.close()


def test_open_close_motion_uses_two_bounded_actuators_and_one_coupling(gripper):
    assert (gripper.model.nq, gripper.model.nu, gripper.model.neq) == (2, 2, 1)
    assert gripper.model.actuator_forcerange == pytest.approx(np.array([[-20, 20], [-20, 20]]))
    for target in (0.02, -0.015, 0.02):
        command = JointTargets(
            "hand",
            ("finger_1_joint", "finger_2_joint"),
            position=(target, target),
            kp=(1000.0, 1000.0),
            kd=(10.0, 10.0),
        )
        # The public backend step applies actions; deterministic mj_step advances physics thereafter.
        gripper.advance(0, [command])
        for _ in range(500):
            mujoco.mj_step(gripper.model, gripper.data)
        assert gripper.data.qpos == pytest.approx([target, target], abs=0.0002)


def test_fingers_remain_coupled_under_an_asymmetric_load(gripper):
    gripper.data.qfrc_applied[0] = 5.0
    for _ in range(500):
        mujoco.mj_step(gripper.model, gripper.data)
    assert abs(gripper.data.qpos[0] - gripper.data.qpos[1]) < 0.001
