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

from math import pi
from pathlib import Path

import pytest

pytest.importorskip("mujoco._usd")
pytest.importorskip("pxr")

from dimos.simulation.scenes import author
from dimos.simulation.scenes.package import pack_scene
from dimos.simulation.scenes.passage import Passage, probe
from dimos.simulation.scenes.usd_scene import build_scene, compile_scene, scene_usd
from dimos.utils.usd_utils.frames import usd_frame_names


def test_packaged_container_accepts_a_centered_part_and_blocks_an_offset_one(
    tmp_path: Path,
) -> None:
    stage = author.new_stage()
    color = (0.3, 0.4, 0.5)
    author.support(stage, "/world/deck", (0, 0, 0.7), (1, 0.5), 0.03, color)
    bin_prim = author.open_container(
        stage, "/world/bin", (0, 0, 0.7), (0.2, 0.15, 0.1), (0.18, 0.13), 0.01, color, yaw=pi / 2
    )
    author.bind_friction(bin_prim, "/world/polymer", 0.35)
    part = author.round_profile(
        stage, "/world/item", (0, 0, 0.9), [(0, 0.018), (0.03, 0.018), (0.05, 0.025)], color
    )
    author.body(part, 0.1, 0.023, (0.00004, 0.00004, 0.00003))
    author.bind_solid_finishes(stage, {"paint": (color, 0.5, 0.1)})
    path = tmp_path / "cell.usda"
    stage.GetRootLayer().Export(str(path))
    package = tmp_path / "cell.usdz"

    receipt = pack_scene(path, package)
    scene = scene_usd(package)
    passage = Passage(
        subject="/world/item",
        support="/world/bin/base_contact",
        waypoints=((0, 0, 0.9), (0, 0, 0.72)),
    )
    release = probe(scene, passage)
    # At -45 mm the cylindrical foot clears the side but the flared rim hits it.
    blocked = probe(
        scene, passage.model_copy(update={"waypoints": ((-0.045, 0, 0.9), (-0.045, 0, 0.72))})
    )

    assert release.status == "passed"
    assert release.support_contacts == ("/world/bin/base_contact",)
    assert release.mass_kg == pytest.approx(0.1)
    assert receipt["sliding_friction"]["/world/bin/base_contact"] == pytest.approx(0.35)
    assert blocked.reason == "blocked path"
    assert blocked.pair == ("/world/item/contact_1", "/world/bin/y_plus_contact")


def test_sensor_import_omits_mount_volumes_and_independent_contacts(tmp_path: Path) -> None:
    stage = author.new_stage()
    author.spawn(stage, "/world/stand", (0, 0, 0), (1, 1, 2), offset=(0, 0, 1))
    author.support(stage, "/world/shelf", (0, 0, 1), (2, 1), 0.05, (1, 1, 1))
    author.round_profile(
        stage,
        "/world/shaft",
        (0, 0, 1),
        [(0, 0.05), (0.5, 0.04), (1, 0.05)],
        (0, 0, 1),
        contacts=[(0, 0.05), (0.3, 0.05), (0.3, 0.04), (1, 0.04)],
    )
    path = tmp_path / "cell.usda"
    stage.GetRootLayer().Export(str(path))
    scene = scene_usd(path)

    sensor = build_scene(scene, kinematic=True).compile()
    physics = compile_scene(scene)

    assert "world/stand" in usd_frame_names(scene.usd)
    assert {sensor.geom(i).name for i in range(sensor.ngeom)} == {
        "/world/shelf/top",
        "/world/shaft/surface",
    }
    assert physics.geom("/world/shelf/top_contact").pos[2] == pytest.approx(0.975)
    assert physics.geom("/world/shaft/contact_0").size[0] == pytest.approx(0.05)
    assert physics.geom("/world/shaft/contact_2").size[0] == pytest.approx(0.04)


def test_palette_preserves_existing_geometry_and_unrelated_colors() -> None:
    stage = author.new_stage()
    author.box(stage, "/world/panel", (0, 0, 0), (1, 1, 1), (0, 1, 0))
    author.box(stage, "/world/label", (0, 0, 1), (1, 1, 0.1), (1, 0, 0))
    panel = stage.GetPrimAtPath("/world/panel")
    panel.GetAttribute("size").Set(2.0)

    author.bind_solid_finishes(stage, {"green": ((0, 1, 0), 0.3, 0)})

    assert max(p[2] for p in panel.GetAttribute("points").Get()) == 1
    assert str(panel.GetRelationship("material:binding").GetTargets()[0]) == "/world/Looks/green"
    assert not stage.GetPrimAtPath("/world/label").GetRelationship("material:binding")
