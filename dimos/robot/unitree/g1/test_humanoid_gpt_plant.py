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

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.control.humanoid_gpt.constants import TORQUE_LIMIT
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.body_sim import G1BodySim, G1BodySimConfig
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySimConfig
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.utils.usd_utils.layers import usd_under_namespace

pytestmark = pytest.mark.self_hosted


@pytest.fixture(params=[G1BodySimConfig, G1Dex1BodySimConfig], ids=["g1", "g1_dex1"])
def backend(request):
    robot = request.param().usd
    world = UsdModel.from_layer(
        usd_under_namespace(robot.usd, "robot", robot.asset_root), source_path=robot.source_path
    )
    backend = MujocoBackend(world, [SimulatedRobot("robot", robot, free=False)])
    try:
        yield backend
    finally:
        backend.close()


def test_motor_force_matches_hgpt_5010_limits_after_gain_changes(backend):
    """Large policy target changes cannot request unlimited simulated torque."""
    model, data = backend.model, backend.data
    names = tuple(G1BodySim.usd_joint(name) for name in G1_JOINT_NAMES)
    joints = [model.joint(f"robot/{name}") for name in names]
    limits = TORQUE_LIMIT

    joint_ids = [joint.id for joint in joints]
    dofs = [joint.dofadr[0] for joint in joints]
    assert model.jnt_actfrclimited[joint_ids].all()
    np.testing.assert_allclose(model.jnt_actfrcrange[joint_ids], np.column_stack((-limits, limits)))
    # All targets stay inside the position envelope while each motor requests
    # more than its rated force. Rejecting invalid targets is a separate check.
    low, high = model.jnt_range[joint_ids].T
    centers = (low + high) * 0.5
    excursion = (high - low) * 0.4
    gains = np.maximum(300.0, 2.0 * limits / excursion)
    data.qpos[model.jnt_qposadr[joint_ids]] = centers
    for sign in (-1, 1):
        current = np.array([data.qpos[joint.qposadr[0]] for joint in joints])
        backend.advance(
            0,
            [
                JointTargets(
                    "robot",
                    names,
                    position=tuple(current + sign * excursion),
                    kp=tuple(gains),
                    kd=(1.0,) * 29,
                )
            ],
        )

        mujoco.mj_forward(model, data)
        # Raw actuator force can exceed a limit; MuJoCo clamps the force applied
        # to each joint after summing its actuators.
        np.testing.assert_allclose(data.qfrc_actuator[dofs], sign * limits)
