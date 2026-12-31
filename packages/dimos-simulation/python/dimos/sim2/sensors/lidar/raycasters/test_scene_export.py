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

"""export_scene_cache must write exactly the geoms RaySceneRaycaster.load casts: the native lidar's cast is only as faithful as this export."""

import json
from pathlib import Path

import mujoco
import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
import dimos.sim2.description
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.sensors.lidar.raycasters.ray_scene import scene_geoms, take_world_meshes
from dimos.sim2.sensors.lidar.raycasters.scene_export import export_scene_cache
from dimos.simulation.sim_world.body import SCENE_VISUAL_GROUP

pytestmark = pytest.mark.self_hosted  # Requires MuJoCo's native USD importer.


@pytest.fixture
def pushers_world(mujoco_usd) -> UsdModel:
    return UsdModel.from_file(
        Path(dimos.sim2.description.__file__).parent / "fixtures" / "pushers.usda"
    )


def test_exported_cache_matches_what_the_raycaster_itself_builds(pushers_world, tmp_path):
    output = tmp_path / "cache.json"
    export_scene_cache(pushers_world, (), cast_group=SCENE_VISUAL_GROUP, output=output)
    cache = json.loads(output.read_text())

    spec = build_optical_scene(pushers_world, cast_group=SCENE_VISUAL_GROUP)
    world_triangles = take_world_meshes(spec, SCENE_VISUAL_GROUP)
    geometry = MujocoGeometry(spec.compile(), scene_revision(pushers_world))
    geometry.select_surfaces(())
    model, data = geometry.model, geometry.data
    mujoco.mj_kinematics(model, data)
    geoms = scene_geoms(model, data, groups=(SCENE_VISUAL_GROUP,), world_triangles=world_triangles)

    assert cache["scene_revision"] == geometry.revision
    np.testing.assert_array_equal(cache["fixed_vertices"], geoms.fixed_vertices.tolist())
    np.testing.assert_array_equal(cache["fixed_faces"], geoms.fixed_faces.tolist())
    assert len(cache["bodies"]) == len(geoms.bodies)
    for entry, body, (vertices, faces) in zip(
        cache["bodies"], geoms.bodies, geoms.body_meshes, strict=True
    ):
        assert entry["body_path"] == geometry.body_ids[body - 1]
        np.testing.assert_array_equal(entry["vertices"], vertices.astype(np.float32).tolist())
        np.testing.assert_array_equal(entry["faces"], faces.astype(np.uint32).tolist())
    assert len(cache["planes"]) == len(geoms.planes)
    assert len(cache["rounded"]) == len(geoms.rounded)
    # A second export of the same scene is byte-identical: the cache can be committed or reused across runs.
    again = tmp_path / "again.json"
    export_scene_cache(pushers_world, (), cast_group=SCENE_VISUAL_GROUP, output=again)
    assert output.read_bytes() == again.read_bytes()
