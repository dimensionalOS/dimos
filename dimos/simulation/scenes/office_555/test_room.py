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

pytest.importorskip("pxr")

from pxr import Usd, UsdGeom

from dimos.sim2.scene import scene_spawn_points, spawn_frames_in_file


@pytest.mark.self_hosted
def test_office_555_has_spawn_points_on_both_floors_and_for_objects() -> None:
    from dimos.simulation.scenes.office_555.room import SCENE

    names = {frame.rpartition("/")[2] for frame in spawn_frames_in_file(SCENE)}
    assert {"main", "left", "right", "overview"} <= names
    assert len([n for n in names if n.startswith("ground_") and "_on_" not in n]) >= 15
    assert len([n for n in names if n.startswith("upper_") and "_on_" not in n]) >= 10
    assert len([n for n in names if "_on_" in n]) >= 10

    stage = Usd.Stage.Open(str(SCENE))
    cache = UsdGeom.XformCache()
    floors = {
        round(
            cache.GetLocalToWorldTransform(
                stage.GetPrimAtPath(f"/{point.frame}")
            ).ExtractTranslation()[2],
            1,
        )
        for point in scene_spawn_points(SCENE.read_text(), SCENE.parent)
        if point.name.startswith(("ground_", "upper_")) and "_on_" not in point.name
    }
    assert floors == {0.0, 4.7}
