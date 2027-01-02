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
from dimos.sim2.description import (
    materialize_scene,
    scene_gravity,
)
from dimos.utils.usd_utils.pxr import load_pxr


def _room(directory, part: str) -> UsdModel:
    directory.mkdir(parents=True)
    (directory / "part.usda").write_text(
        f'#usda 1.0\n(defaultPrim = "{part}")\ndef Cube "{part}" {{}}\n'
    )
    room = directory / "room.usda"
    room.write_text(
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        '    def "object" (prepend references = @part.usda@) {}\n}\n'
    )
    return UsdModel.from_file(room)


def test_a_scene_from_a_relative_path_resolves_its_files_beside_it(tmp_path, monkeypatch):
    pytest.importorskip("pxr")
    _room(tmp_path / "fixtures", "box")
    monkeypatch.chdir(tmp_path)
    cached = materialize_scene(UsdModel.from_file("fixtures/room.usda"))
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(cached.source_path))
    assert stage.GetPrimAtPath("/world/object").GetTypeName() == "Cube"


@pytest.mark.parametrize(
    "physics_scene, gravity",
    [
        ("", (0.0, 0.0, -9.81)),
        ('def PhysicsScene "physics" {}', (0.0, 0.0, -9.81)),
        (
            'def PhysicsScene "physics" {\n'
            "    vector3f physics:gravityDirection = (1, 0, 0)\n"
            "    float physics:gravityMagnitude = 1.62\n}",
            (1.62, 0.0, 0.0),
        ),
    ],
)
def test_gravity_comes_from_the_scenes_physics_scene_prim(physics_scene, gravity):
    pytest.importorskip("pxr")
    usd = f'#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {{}}\n{physics_scene}\n'
    assert scene_gravity(UsdModel.from_layer(usd)) == pytest.approx(gravity)
