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

"""Exercise the cylinder proposal on the existing xArm7 pick scene.

The test supplies pose truth and a local kinematics fixture for JacobianIK.
Only actuator targets change after setup. MuJoCo determines contacts and lift.
"""

from contextlib import nullcontext
from types import SimpleNamespace
from typing import cast

import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest
from scipy.spatial.transform import Rotation

from dimos.manipulation.grasping.cylinder import cylinder_grasp
from dimos.manipulation.planning.kinematics.jacobian_ik import JacobianIK
from dimos.manipulation.planning.spec.protocols import WorldSpec
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.xarm.config import XARM7_SIM_PATH

pytestmark = [pytest.mark.self_hosted, pytest.mark.mujoco]


class _ArmKinematics:
    """Only the queries used by the iterative solver. Live state is separate."""

    def __init__(self, model: mujoco.MjModel) -> None:
        self.model = model
        self.scratch = mujoco.MjData(model)
        self.site = model.site("link_tcp").id

    def get_prepared_model(self) -> SimpleNamespace:
        return SimpleNamespace(
            joint_space=SimpleNamespace(position_limits=lambda: self.model.jnt_range[:7].T)
        )

    def scratch_context(self) -> nullcontext[mujoco.MjData]:
        return nullcontext(self.scratch)

    def set_joint_state(self, data: mujoco.MjData, joints: JointState) -> None:
        data.qpos[:7] = joints.position
        mujoco.mj_forward(self.model, data)

    def get_ee_pose(self, data: mujoco.MjData) -> Pose:
        quat = Rotation.from_matrix(data.site_xmat[self.site].reshape(3, 3)).as_quat()
        return Pose(data.site_xpos[self.site].tolist(), quat.tolist())

    def get_jacobian(self, data: mujoco.MjData) -> NDArray[np.float64]:
        jac = np.zeros((6, self.model.nv))
        mujoco.mj_jacSite(self.model, data, jac[:3], jac[3:], self.site)  # type: ignore[attr-defined]
        return jac[:, :7]


@pytest.mark.parametrize("sideways", [False, True])
def test_cylinder_pick_with_both_xarm_pads(sideways: bool) -> None:
    model = mujoco.MjModel.from_xml_path(str(XARM7_SIM_PATH))
    data = mujoco.MjData(model)
    data.qpos[:7] = model.key_qpos[0, :7]
    data.ctrl[:] = model.key_ctrl[0]
    body = model.body("orange_cylinder")
    if sideways:
        start = model.jnt_qposadr[body.jntadr[0]]
        data.qpos[start + 2] = 0.1402
        data.qpos[start + 3 : start + 7] = Rotation.from_euler("y", 90, degrees=True).as_quat(
            scalar_first=True
        )
    mujoco.mj_step(model, data, nstep=200)
    x, y, z = data.xpos[body.id]
    axis = data.xmat[body.id].reshape(3, 3)[:, 2]
    proposal = cylinder_grasp(
        (x, y, z),
        (axis[0], axis[1], axis[2]),
        diameter=0.04,
        height=0.06,
        support_z=0.12,
        heading=np.pi,
        aperture=0.088,
        margin=0.01,
    )
    world = cast("WorldSpec", _ArmKinematics(model))
    solver = JacobianIK()
    names = [model.joint(i).name for i in range(7)]
    # The xArm's pad is behind its tool tip. Keep the tip above the table.
    touch = proposal.pose.position.z - 0.012
    for target_z, ticks, closed in (
        (0.28, 680, False),
        (touch, 770, False),
        (touch, 200, True),
        (0.275, 680, True),
    ):
        start_q = data.ctrl[:7].copy()
        target = PoseStamped(
            position=Vector3(proposal.pose.position.x, proposal.pose.position.y, target_z),
            orientation=proposal.pose.orientation,
        )
        result = solver.solve_iterative(
            world,
            target,
            JointState({"name": names, "position": start_q.tolist()}),
            position_tolerance=0.0001,
            orientation_tolerance=0.002,
        )
        assert result.is_success() and result.joint_state, result.message
        delta = np.asarray(result.joint_state.position) - start_q
        for tick in range(ticks):
            u = (tick + 1) / ticks
            data.ctrl[:7] = start_q + delta * u**2 * (3 - 2 * u)
            data.ctrl[7] = 255 if closed else 0
            mujoco.mj_step(model, data)
        mujoco.mj_step(model, data, nstep=180)
    assert data.xpos[body.id, 2] - z >= 0.05
    touching = set()
    for contact in data.contact:
        a, b = model.geom_bodyid[contact.geom]
        if body.id in (a, b):
            touching.add(model.body(b if a == body.id else a).name)
    assert touching == {"left_finger", "right_finger"}
