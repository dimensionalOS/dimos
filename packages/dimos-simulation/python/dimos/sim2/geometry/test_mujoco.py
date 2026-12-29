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

import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.mujoco import build_scene


@pytest.mark.self_hosted
@pytest.mark.parametrize("kinematic", [False, True], ids=["physics", "sensors"])
def test_referenced_and_inherited_spawn_guides_are_left_out(mujoco_usd, tmp_path, kinematic):
    # A spawn point from a referenced layer, and one whose volume takes guide purpose from its spawn point.
    (tmp_path / "spots.usda").write_text("""#usda 1.0
(defaultPrim = "spots")
def Xform "spots" {
    def Xform "referenced" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        def Cube "volume" {
            uniform token purpose = "guide"
            double size = 1
        }
    }
    def Xform "inherited" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        uniform token purpose = "guide"
        def Cube "volume" {
            double size = 1
        }
    }
}
""")
    source = tmp_path / "world.usda"
    source.write_text("""#usda 1.0
(defaultPrim = "world")
def Xform "world" {
    def Cube "floor" {
        double size = 1
    }
    def Xform "spots" (prepend references = @spots.usda@</spots>) {
    }
}
""")
    names = [
        geom.name for geom in build_scene(UsdModel.from_file(source), kinematic=kinematic).geoms
    ]
    assert len(names) == 1
    assert names[0].endswith("/floor")
