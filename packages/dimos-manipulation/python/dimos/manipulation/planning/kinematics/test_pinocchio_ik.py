# Copyright 2025-2026 Dimensional Inc.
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

from pathlib import Path

import numpy as np

from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK, PinocchioIK
from dimos.robot.assets.model import RobotModel


def test_fk_and_ik_share_single_joint_urdf(tmp_path: Path) -> None:
    urdf = tmp_path / "slider.urdf"
    urdf.write_text(
        """<robot name="slider">
        <link name="base"/>
        <link name="tip"/>
        <joint name="slide" type="prismatic">
            <parent link="base"/><child link="tip"/><axis xyz="1 0 0"/>
            <limit lower="-1" upper="1" effort="1" velocity="1"/>
        </joint>
        </robot>"""
    )
    fk = PinocchioFK(RobotModel.from_file(urdf), ["slide"], "base", ["tip"])
    ik = PinocchioIK.from_model_path(urdf, ee_joint_id=1)
    xyz_wxyz = fk.xyz_wxyz([0.25], "tip")
    np.testing.assert_allclose(xyz_wxyz, [0.25, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0])
    target = ik.forward_kinematics(np.array([0.25]))
    np.testing.assert_allclose(target.translation, xyz_wxyz[:3])
    q, converged, error = ik.solve(target, np.zeros(1))
    assert converged, error
    np.testing.assert_allclose(q, [0.25], atol=1e-4)
