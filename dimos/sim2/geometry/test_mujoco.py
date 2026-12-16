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

from pathlib import Path

import pytest

from dimos.sim2.geometry.mujoco import compile_scene
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import scene_usd


def test_scene_and_world_import_the_same_measured_friction(tmp_path: Path) -> None:
    usd = tmp_path / "contact.usda"
    usd.write_text("""#usda 1.0
(
    defaultPrim = "world"
    upAxis = "Z"
    metersPerUnit = 1
)
def Xform "world"
{
    def Material "rubber" (prepend apiSchemas = ["PhysicsMaterialAPI"])
    {
        float physics:dynamicFriction = 0.37
    }
    def Xform "bench" (prepend apiSchemas = ["MaterialBindingAPI"])
    {
        rel material:binding:physics = </world/rubber>
        def Cube "pad" (prepend apiSchemas = ["PhysicsCollisionAPI"])
        {
            double size = 0.1
        }
    }
    def Cube "other" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {
        double size = 0.1
    }
}
""")
    for model in (compile_scene(scene_usd(usd)), compile_world(usd).compile()):
        assert model.geom("/world/bench/pad").friction[0] == pytest.approx(0.37)
        assert model.geom("/world/other").friction[0] == pytest.approx(1.0)
