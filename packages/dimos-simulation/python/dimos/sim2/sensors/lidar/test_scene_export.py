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

"""export_scene_cache must write exactly the geoms scene_geoms picks: the native lidar's cast is only as faithful as this export."""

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
from dimos.sim2.sensors.lidar.scene_export import (
    UncastableSceneError,
    export_scene_cache,
    scene_geoms,
    take_world_meshes,
)
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP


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


# A unit right triangle, as a world mesh asset.
_TRIANGLE = 'vertex="0 0 0  1 0 0  0 1 0" face="0 1 2"'


def _compiled(xml: str) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    return model, data


def test_world_meshes_are_taken_placed_and_leave_a_hidden_stand_in() -> None:
    spec = mujoco.MjSpec.from_string(f"""<mujoco>
<asset>
  <mesh name="placed" {_TRIANGLE} scale="2 2 2"/>
  <mesh name="hidden" {_TRIANGLE}/>
  <mesh name="shared" {_TRIANGLE}/>
</asset>
<worldbody>
  <geom name="placed" type="mesh" mesh="placed" pos="0 0 1" group="{SCENE_VISUAL_GROUP}"/>
  <geom name="hidden" type="mesh" mesh="hidden" group="{COLLISION_GROUP}"/>
  <geom name="shared_a" type="mesh" mesh="shared" group="{SCENE_VISUAL_GROUP}"/>
  <geom name="shared_b" type="mesh" mesh="shared" pos="1 0 0" group="{SCENE_VISUAL_GROUP}"/>
</worldbody>
</mujoco>""")
    vertices, faces = take_world_meshes(spec, SCENE_VISUAL_GROUP)
    # Only the placed mesh is cast: scaled by its mesh, then moved by its geom.
    assert vertices.tolist() == [[0, 0, 1], [2, 0, 1], [0, 2, 1]]
    assert faces.tolist() == [[0, 1, 2]]
    for name in ("placed", "hidden"):
        geom = spec.geom(name)
        assert (geom.group, geom.contype, geom.conaffinity) == (COLLISION_GROUP, 0, 0)
        assert len(spec.mesh(name).uservert) == 12
    # A mesh two geoms use stays as it is.
    assert len(spec.mesh("shared").userface) == 3
    assert spec.geom("shared_a").group == SCENE_VISUAL_GROUP


def test_scene_geoms_join_static_triangles_and_keep_moving_ones_per_body() -> None:
    model, data = _compiled("""<mujoco>
<asset>
  <mesh name="wedge" vertex="0 0 0  1 0 0  0 1 0  0 0 1" face="0 2 1  0 1 3  0 3 2  1 2 3"/>
  <hfield name="ground" nrow="2" ncol="3" size="1 1 0.5 0.1" elevation="0 0 0  1 1 1"/>
</asset>
<worldbody>
  <geom name="wall" type="box" size="1 1 1" pos="5 0 0"/>
  <geom name="ground" type="hfield" hfield="ground"/>
  <geom name="floor" type="plane" size="1 1 1"/>
  <body name="cart" pos="0 0 2">
    <freejoint/>
    <geom name="wedge" type="mesh" mesh="wedge"/>
    <geom name="ball" type="sphere" size="0.1"/>
  </body>
</worldbody>
</mujoco>""")
    extra = (np.zeros((3, 3), dtype=np.float32), np.array([[0, 1, 2]], dtype=np.uint32))
    geoms = scene_geoms(model, data, groups=(0,), world_triangles=extra)
    # The extra triangle, the box's 12, then the heightfield's top: 2 cells of 2 triangles.
    assert len(geoms.fixed_faces) == 1 + 12 + 4
    assert geoms.fixed_faces.max() == len(geoms.fixed_vertices) - 1
    # Its top surface: one row of the grid on the floor, the other raised to the full elevation.
    assert sorted(geoms.fixed_vertices[-6:, 2].tolist()) == pytest.approx([0, 0, 0, 0.5, 0.5, 0.5])
    assert geoms.bodies.tolist() == [model.body("cart").id]
    ((vertices, faces),) = geoms.body_meshes
    # The compiled tetrahedron, in its body's frame.
    assert (len(vertices), len(faces)) == (4, 4)
    assert geoms.planes.tolist() == [model.geom("floor").id]
    assert geoms.rounded.tolist() == [model.geom("ball").id]


def test_a_heightfield_on_a_moving_body_cannot_be_cast() -> None:
    model, data = _compiled("""<mujoco>
<asset><hfield name="ground" nrow="2" ncol="2" size="1 1 0.5 0.1"/></asset>
<worldbody>
  <body name="cart">
    <freejoint/>
    <geom type="hfield" hfield="ground"/>
    <geom type="box" size="0.1 0.1 0.1"/>
  </body>
</worldbody>
</mujoco>""")
    with pytest.raises(UncastableSceneError, match="heightfield on a moving body"):
        scene_geoms(model, data, groups=(0,))
