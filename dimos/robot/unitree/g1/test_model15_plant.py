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

"""Check the compiled dynamics, not just authored USD attribute values."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1BodySimConfig
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySimConfig
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.utils.usd_utils.layers import usd_under_namespace

pytestmark = pytest.mark.self_hosted


@pytest.mark.parametrize("config", [G1BodySimConfig, G1Dex1BodySimConfig])
def test_model15_compiles_motor_inertia_friction_and_joint_force_limits(config):
    robot = config(plant="model15").usd
    world = UsdModel.from_layer(
        usd_under_namespace(robot.usd, "robot", robot.asset_root), source_path=robot.source_path
    )
    backend = MujocoBackend(world, [SimulatedRobot("robot", robot, free=False)])
    try:
        model, data = backend.model, backend.data
        # Independently transcribed representative motor families from pinned
        # Model15 YAML. This catches Newton-vs-MuJoCo schema precedence and units.
        cases = {
            "left_hip_pitch_joint": (0.025101925, 139.0, [-2.5307, 2.8798]),
            "right_hip_yaw_joint": (0.01017752, 88.0, [-2.7576, 2.7576]),
            "left_ankle_pitch_joint": (0.00721945, 35.0, [-0.87267, 0.5236]),
            "waist_pitch_joint": (0.00721945, 35.0, [-0.52, 0.52]),
            "left_elbow_joint": (0.003609725, 25.0, [-1.0472, 2.0944]),
            "right_wrist_yaw_joint": (0.0021812, 10.0, [-1.61443, 1.61443]),
        }
        for name, (armature, effort, limits) in cases.items():
            joint = model.joint(f"robot/{name}")
            assert model.dof_armature[joint.dofadr[0]] == pytest.approx(armature)
            assert model.dof_frictionloss[joint.dofadr[0]] == 0
            np.testing.assert_allclose(model.jnt_range[joint.id], limits, atol=1e-6)
            assert model.jnt_actfrclimited[joint.id]
            np.testing.assert_allclose(model.jnt_actfrcrange[joint.id], [-effort, effort])
            # Exercise force saturation with a valid target from the middle of the joint range.
            current = float(np.mean(model.jnt_range[joint.id]))
            data.qpos[joint.qposadr[0]] = current
            target = current + 2 * effort / 1000
            backend.advance(
                0, [JointTargets("robot", (name,), position=(target,), kp=(1000,), kd=(1,))]
            )

            mujoco.mj_forward(model, data)
            assert data.qfrc_actuator[joint.dofadr[0]] == pytest.approx(effort)
    finally:
        backend.close()
