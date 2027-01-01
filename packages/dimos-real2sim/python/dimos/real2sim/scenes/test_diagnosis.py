# Copyright 2026-2027 Dimensional Inc.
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

from dimos.real2sim.scenes.diagnosis import Diagnosis, _group_views, complementary, surface_colors
from dimos.real2sim.survey.landmarks import CameraView
from dimos.robot.assets.model import UsdModel


def view(x: float = 0) -> CameraView:
    return CameraView(
        center=(x, 0, 0),
        camera_from_world=np.eye(3).tolist(),
        width=100,
        height=80,
        intrinsics=(100, 50, 40, 0),
    )


def test_surface_colors_keep_finishes_separate_and_exclude_edges_and_invalid_lens_pixels() -> None:
    ids = np.zeros((8, 11), dtype=np.int32)
    ids[1:7, 1:6], ids[1:7, 6:10] = 2, 4
    rgb = np.zeros((*ids.shape, 3), dtype=np.uint8)
    rgb[ids == 2], rgb[ids == 4] = (5, 6, 8), (113, 41, 12)
    photo = rgb + 2
    photo[:, 5] = 255
    valid = np.ones(ids.shape, bool)
    valid[3, 3] = False
    values = surface_colors(ids, photo, rgb, valid)
    assert set(values) == {2, 4}
    assert values[2] == {"pixels": 11, "photo": [7, 8, 10], "simulation": [5, 6, 8]}
    assert values[4] == {"pixels": 8, "photo": [115, 43, 14], "simulation": [113, 41, 12]}


def test_second_proposal_trades_redundant_area_for_a_second_vantage() -> None:
    cameras = {k: view(x) for k, x in zip("abc", (0, 0.01, 2), strict=True)}
    assert complementary({"a": 100, "b": 99, "c": 40}, cameras) == ["a", "c", "b"]


def test_floating_object_and_missing_depth_return_get_independent_evidence(tmp_path: Path) -> None:
    pytest.importorskip("mujoco._usd")
    pytest.importorskip("pxr")
    scene = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "floor" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1
    }
    def Xform "bin" {
        def Cube "base" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double size = .1
            double3 xformOp:translate = (0, 0, .58)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}
""")
    camera = view()
    queues = Diagnosis(
        scene,
        ("", "/world/floor", "/world/bin/base"),
        {"/world/bin": "/world/floor", "/world/lost": "/world/bin"},
    )
    shape = (80, 100)
    ids = np.ones(shape, np.int32)
    ids[40:60, 20:40] = 2
    depth = np.full(shape, 2.0, np.float32)
    reference = np.zeros(shape, np.float32)
    reference[20:30, 40:50] = 1
    reference[45:55, 25:35] = 2.2
    photo = np.zeros((*shape, 3), np.uint8)
    rgb = photo.copy()
    rgb[ids == 2] = 120
    queues.record(
        tmp_path,
        "frame_1.jpg",
        camera,
        ids,
        photo,
        rgb,
        depth,
        np.ones(shape, bool),
        reference,
        0.02,
        photo.copy(),
    )
    result = queues.report({"frame_1.jpg": camera})
    lost, box, ground = result["objects"]
    assert lost["physical"]["support_issue"] == "no interacting collider pair"
    assert box["path"] == "/world/bin"
    assert box["physical"]["support_distance_m"] == pytest.approx(0.03)
    assert box["rgb_mae"] == 120
    assert box["rgb_contribution"] == pytest.approx(6)
    assert result["unassigned_rgb_contribution"] == 0
    assert box["views"]["frame_1.jpg"]["too_near"] == 100
    assert ground["rgb_mae"] == 0
    (region,) = result["unexplained"]
    assert region["pixels"] == 100
    assert region["xywh"] == [40, 20, 10, 10]
    assert region["median_relative_error"] == 1
    assert region["center_m"] == pytest.approx([-0.05, -0.15, 1.0])
    assert result["object_paths"][2] == "/world/bin"


def test_unexplained_regions_link_views_without_chaining_across_a_row() -> None:
    def patch(name: str, x: float, priority: float) -> dict[str, object]:
        return dict(image=name, center_m=[x, 0.0, 0.0], radius_m=0.1, pixels=18, priority=priority)

    views = {k: view(i) for i, k in enumerate("abcd")}
    groups = _group_views(
        [patch("a", 0.0, 4.0), patch("b", 0.09, 3.0), patch("c", 0.18, 1.0), patch("d", 1.0, 5.0)],
        views,
    )
    assert len(groups) == 3
    assert groups[0]["sum_priority"] == 7
    assert set(groups[0]["views"]) == set(groups[0]["proposals"]) == {"a", "b"}
    assert groups[1]["image"] == "d"
    assert groups[2]["image"] == "c"


def test_rgb_contributions_count_unassigned_rays_and_weight_views_equally(tmp_path: Path) -> None:
    pytest.importorskip("mujoco._usd")
    pytest.importorskip("pxr")
    scene = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "wall" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1
    }
}
""")
    queues = Diagnosis(scene, ("", "/world/sign", "/world/wall"), {})
    camera = view()
    ids = np.full((80, 100), 2, np.int32)
    ids[:, :10] = 1
    rgb = np.full((80, 100, 3), 50, np.uint8)
    rgb[:, :10] = 100
    photo = np.zeros_like(rgb)
    valid = np.ones_like(ids, bool)
    depth = np.ones_like(ids, np.float32)

    queues.record(tmp_path, "one", camera, ids, photo, rgb, depth, valid, None, 0.02, photo.copy())
    ids[:] = 0
    valid[:, :50] = False
    queues.record(tmp_path, "two", camera, ids, photo, rgb, depth, valid, None, 0.02, photo.copy())

    report = queues.report({"one": camera, "two": camera})
    wall, sign = report["objects"]
    assert wall["path"] == "/world/wall"
    assert wall["rgb_contribution"] == pytest.approx(22.5)
    assert sign["rgb_contribution"] == pytest.approx(5)
    assert report["unassigned_rgb_contribution"] == pytest.approx(25)
