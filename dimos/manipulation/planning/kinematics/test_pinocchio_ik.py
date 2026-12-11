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
import pytest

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


@pytest.mark.parametrize("base", ["world", "rotor"])
def test_frame_velocity_removes_moving_base_rotation(tmp_path, base):
    urdf = tmp_path / "rotor.urdf"
    urdf.write_text("""<robot name="rotor">
      <link name="world"/><link name="rotor"/><link name="sensor"/>
      <joint name="turn" type="revolute">
        <parent link="world"/><child link="rotor"/><axis xyz="0 0 1"/>
        <limit lower="-3" upper="3" effort="1" velocity="10"/>
      </joint>
      <joint name="mount" type="fixed">
        <parent link="rotor"/><child link="sensor"/><origin xyz="2 0 0"/>
      </joint>
    </robot>""")
    fk = PinocchioFK(RobotModel.from_file(urdf), ["turn"], base, ["sensor"])
    motion = fk.frame_velocities([np.pi / 2], [3], ["sensor"])["sensor"]
    expected = {"world": ([-6, 0, 0], [0, 0, 3]), "rotor": ([0, 0, 0], [0, 0, 0])}
    np.testing.assert_allclose(tuple(motion.linear), expected[base][0], atol=1e-12)
    np.testing.assert_allclose(tuple(motion.angular), expected[base][1], atol=1e-12)


def test_frame_velocity_rejects_nonfinite_or_incomplete_state(tmp_path):
    urdf = tmp_path / "joint.urdf"
    urdf.write_text("""<robot name="joint"><link name="base"/><link name="tip"/>
      <joint name="turn" type="revolute"><parent link="base"/>
      <child link="tip"/><axis xyz="0 0 1"/>
      <limit lower="-3" upper="3" effort="1" velocity="10"/></joint></robot>""")
    fk = PinocchioFK(RobotModel.from_file(urdf), ["turn"], "base", ["tip"])
    for q, dq in (([], [0]), ([0], []), ([0], [np.nan]), ([np.inf], [0])):
        with pytest.raises(ValueError, match="finite position and velocity"):
            fk.frame_velocities(q, dq, ["tip"])
