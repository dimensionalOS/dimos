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
from zipfile import ZipFile

import cv2
import numpy as np
import pytest

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")

from dimos.simulation.scenes.package import pack_scene
from dimos.simulation.scenes.usd_scene import scene_revision, scene_usd
from dimos.utils.usd_utils.pxr import load_pxr


def test_archive_relocates_flattened_dependencies_and_applies_identified_physics(tmp_path: Path):
    material = tmp_path / "measured.usda"
    material.write_text("""#usda 1.0
over "world"
{
    over "pad"
    {
        float physics:dynamicFriction = 0.37
    }
}
""")
    assets = tmp_path / "artist"
    assets.mkdir()
    assert cv2.imwrite(str(assets / "ink.png"), np.full((8, 8, 3), 122, np.uint8))
    (assets / "body.usda").write_text("""#usda 1.0
def Cube "piece" (prepend apiSchemas = ["PhysicsCollisionAPI"])
{
    double size = 0.1
    custom asset sourcePattern = @ink.png@
}
""")
    root = tmp_path / "source.usda"
    root.write_text("""#usda 1.0
(
    defaultPrim = "world"
    upAxis = "Z"
    metersPerUnit = 1
)
def Xform "world"
{
    def Material "pad" (prepend apiSchemas = ["PhysicsMaterialAPI"])
    {
        float physics:dynamicFriction = 0.61
    }
    def "sample" (prepend references = @artist/body.usda@</piece>)
    {
        rel material:binding:physics = </world/pad>
    }
}
""")
    target = tmp_path / "delivery.usdz"
    report = pack_scene(root, target, physics=material)
    assert report["sliding_friction"]["/world/sample"] == pytest.approx(0.37)
    assets.rename(tmp_path / "moved")
    root.unlink()
    material.unlink()
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(target))
    assert stage.GetPrimAtPath("/world/sample").GetAttribute("sourcePattern").Get().resolvedPath
    with ZipFile(target) as package:
        assert package.namelist() == ["scene.usda", "world/sample/ink.png"]
        assert str(tmp_path).encode() not in package.read("scene.usda")
        package.extractall(tmp_path / "consumer")
    packaged = scene_usd(target)
    assert scene_revision(packaged.with_hashes()) == report["scene_revision"]
    unpacked = scene_usd(tmp_path / "consumer/scene.usda")
    assert scene_revision(unpacked.with_hashes()) == report["scene_revision"]
    (tmp_path / "consumer/world/sample/ink.png").write_bytes(b"changed")
    assert scene_revision(unpacked.with_hashes()) != report["scene_revision"]
    target.unlink()
    replacement = pack_scene(tmp_path / "consumer/scene.usda", target)
    assert replacement["scene_revision"] != report["scene_revision"]
    assert scene_revision(scene_usd(target).with_hashes()) == replacement["scene_revision"]
    assert scene_revision(packaged.with_hashes()) == report["scene_revision"]
