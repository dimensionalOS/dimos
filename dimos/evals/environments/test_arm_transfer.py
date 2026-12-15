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

"""Invalid fixtures are setup errors, not failures of the program."""

from pathlib import Path

import pytest

pytest.importorskip("mujoco")
from dimos.evals.environments.arm_transfer import ArmTransferConfig, check_target


@pytest.mark.parametrize(
    ("x", "y", "blocked"),
    [(0.49, 0.2, True), (0.5, 0.26, True), (0.54, 0.18, False), (0.56, 0.29, False)],
)
def test_arm_goal_collision(tmp_path: Path, x: float, y: float, blocked: bool) -> None:
    scene = tmp_path / "task.xml"
    scene.write_text("""<mujoco><worldbody>
    <geom name="wall_front" type="box" pos=".505 .3 .155" size=".005 .09 .035"/>
    <geom name="wall_right" type="box" pos=".42 .215 .155" size=".08 .005 .035"/>
    <body name="orange_cylinder" pos=".54 -.14 .15"><freejoint/>
    <geom type="cylinder" size=".02 .03"/></body></worldbody></mujoco>""")
    config = ArmTransferConfig(blueprint=["xarm-sim"], scene=scene, target=(x, y, 0.15))
    if blocked:
        with pytest.raises(ValueError, match="intersects wall"):
            check_target(config)
    else:
        check_target(config)
