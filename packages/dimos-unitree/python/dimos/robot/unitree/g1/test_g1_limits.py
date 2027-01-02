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

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.limits import PD_INTERFACES, Limits, limits, movable_joints
from dimos.robot.assets.model import RobotModel

G1_URDF = Path(__file__).with_name("g1.urdf")
G1_LEG = ("left_hip_pitch", "left_hip_roll", "left_knee")


def test_the_in_repo_g1_drives_every_joint_that_moves() -> None:
    g1 = RobotModel.from_file(G1_URDF)
    table = limits(
        ConnectionConfig(
            source="g1",
            model=g1,
            joint_commands={joint.name: PD_INTERFACES for joint in movable_joints(g1)},
        )
    )
    joints = list(dict.fromkeys(key.rsplit("/", 1)[0] for key in table))
    # 29 motors; the floating base and the fixed sensor mounts are skipped.
    assert len(joints) == 29
    assert joints[0] == "g1/left_hip_pitch_joint"
    assert "g1/floating_base_joint" not in joints
    assert len(table) == 29 * 5


def test_the_in_repo_g1_gets_its_bounds_from_its_model() -> None:
    g1 = RobotModel.from_file(G1_URDF).with_renamed_joints(
        {f"{joint}_joint": joint for joint in G1_LEG}
    )
    table = limits(
        ConnectionConfig(
            source="g1",
            model=g1,
            joint_commands={joint.name: PD_INTERFACES for joint in movable_joints(g1)},
        )
    )
    assert table["g1/left_hip_pitch/position"] == Limits(-2.5307, 2.8798)
    assert table["g1/left_hip_pitch/velocity"] == Limits(-32.0, 32.0)
    assert table["g1/left_hip_pitch/effort"] == Limits(-88.0, 88.0)
    # An asymmetric range, so nothing here is quietly symmetrizing position.
    assert table["g1/left_knee/position"] == Limits(-0.087267, 2.8798)
    assert table["g1/left_knee/effort"] == Limits(-139.0, 139.0)
