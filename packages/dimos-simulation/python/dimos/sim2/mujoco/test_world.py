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

from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.mujoco.world import compile_world

_MATERIALS = """#usda 1.0
def Xform "scene" {
    def Scope "Looks" {
        def Material "grippy" (prepend apiSchemas = ["PhysicsMaterialAPI"]) {
            float physics:dynamicFriction = 0.3
        }
    }
}
"""

_CRATE = """#usda 1.0
(defaultPrim = "crate")
def Xform "crate" {
    def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"]) {
        double size = 0.5
        prepend rel material:binding:physics = </crate/Looks/slick>
    }
    def Scope "Looks" {
        def Material "slick" (prepend apiSchemas = ["PhysicsMaterialAPI"]) {
            float physics:dynamicFriction = 0.2
        }
    }
}
"""

_SCENE = """#usda 1.0
(
    defaultPrim = "scene"
    subLayers = [@./materials.usda@]
)
def Xform "scene" {
    def Cube "floor" (prepend apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"]) {
        double size = 1
        prepend rel material:binding:physics = </scene/Looks/grippy>
    }
    def Xform "crate" (prepend references = @./crate.usda@) {
    }
}
"""


def test_friction_comes_from_materials_in_sublayers_and_references(
    mujoco_usd: None, tmp_path: Path
) -> None:
    for name, text in {
        "materials.usda": _MATERIALS,
        "crate.usda": _CRATE,
        "scene.usda": _SCENE,
    }.items():
        (tmp_path / name).write_text(text)
    model = compile_world(tmp_path / "scene.usda").compile()
    assert model.geom("/scene/floor").friction[0] == pytest.approx(0.3)
    assert model.geom("/scene/crate/box").friction[0] == pytest.approx(0.2)


def test_a_plain_scene_slides_with_the_same_friction_as_a_mounted_one(
    mujoco_usd: None, tmp_path: Path
) -> None:
    for name, text in {
        "materials.usda": _MATERIALS,
        "crate.usda": _CRATE,
        "scene.usda": _SCENE,
    }.items():
        (tmp_path / name).write_text(text)
    plain = build_scene(UsdModel.from_file(tmp_path / "scene.usda"), 2_000_000).compile()
    mounted = compile_world(tmp_path / "scene.usda").compile()
    for geom in ("/scene/floor", "/scene/crate/box"):
        assert plain.geom(geom).friction[0] == pytest.approx(mounted.geom(geom).friction[0])
