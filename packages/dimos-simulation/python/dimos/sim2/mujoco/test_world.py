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

import mujoco
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2._sim2_test_helpers import toy_robot, toy_world
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import layer_file, usd_layer
from dimos.utils.usd_utils.frames import usd_with_frame_names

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


def test_robots_mounted_in_a_scene_compile_into_one_world_free_of_their_mount(
    mujoco_usd: None,
) -> None:
    world, robots = toy_world(toy_robot(), left=(-1.0, 0.0, 1.0), right=(1.0, 0.0, 1.0))
    model = compile_world(usd_layer(world), robots).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.body("left/base").xpos.tolist() == pytest.approx([-1, 0, 1])
    assert data.body("right/base").xpos.tolist() == pytest.approx([1, 0, 1])
    for _ in range(300):
        mujoco.mj_step(model, data)
    for robot in ("left", "right"):
        assert data.body(f"{robot}/base").xpos[2] < 0.5, f"{robot} is welded to the room"


def test_a_robot_with_no_body_in_the_world_is_refused(mujoco_usd: None) -> None:
    toy = toy_robot()
    room, _ = toy_world(toy)
    with pytest.raises(ValueError, match="no body 'toy/Geometry/base' in the world"):
        compile_world(usd_layer(room), [SimulatedRobot("dog", toy)])


def test_bodies_report_their_robots_frame_names_and_named_frames_become_sites_on_what_they_ride(
    mujoco_usd: None,
) -> None:
    toy = toy_robot()
    named = {"toy/Geometry/base": "base_link", "toy/Geometry/base/head/eye": "eye"}
    robot = UsdModel.from_layer(usd_with_frame_names(toy.usd, "dog", named), toy.source_path)
    world, robots = toy_world(robot, dog=(0.0, 0.0, 1.0))
    body_frames: dict[str, str] = {}
    renamed: dict[str, str] = {}
    spec = compile_world(usd_layer(world), robots, body_frames=body_frames, renamed=renamed)
    assert body_frames["dog/base"] == "base_link"
    assert renamed["/scene/dog/toy/Geometry/base/head/neck"] == "dog/neck"
    model = spec.compile()
    eye = model.site("dog/eye")
    assert model.body(int(model.site_bodyid[eye.id])).name == "dog/head"


def test_a_named_frame_outside_every_body_is_a_site_on_the_world(mujoco_usd: None) -> None:
    room, _ = toy_world(toy_robot(), mount=(0.0, 0.0, 3.0))
    named = usd_with_frame_names(room.usd, "", {"scene/mount": "mount"})
    model = compile_world(layer_file(named, "named"), ids=()).compile()
    mount = model.site("mount")
    assert int(model.site_bodyid[mount.id]) == 0
    assert mount.pos.tolist() == pytest.approx([0, 0, 3])


def test_a_spawn_points_volume_neither_collides_nor_renders(
    mujoco_usd: None, tmp_path: Path
) -> None:
    scene = tmp_path / "spots.usda"
    scene.write_text("""#usda 1.0
(defaultPrim = "world")
def Xform "world" {
    def Cube "floor" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
        double size = 1
    }
    def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        def Cube "volume" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            uniform token purpose = "guide"
            double size = 1
        }
    }
}
""")
    model = compile_world(scene, ids=()).compile()
    assert [model.geom(geom).name for geom in range(model.ngeom)] == ["/world/floor"]


_MJCF = """<mujoco>
  <worldbody>
    <body name="dog/base" pos="0 0 1"><geom type="box" size=".1 .1 .1"/></body>
    <body name="cart" pos="2 0 0">
      <geom type="box" size=".3 .3 .1"/>
      <body name="rider/base" pos="0 0 .2"><geom type="box" size=".1 .1 .1"/></body>
    </body>
    <body name="arm/base" pos="-2 0 0">
      <joint name="arm/swing" type="hinge"/>
      <geom type="box" size=".1 .1 .1"/>
    </body>
  </worldbody>
  <keyframe><key name="home" qpos="0"/></keyframe>
</mujoco>
"""


def test_an_mjcf_world_frees_each_unjointed_robot_where_it_rides_and_drops_its_keyframes(
    mujoco_usd: None, tmp_path: Path
) -> None:
    scene = tmp_path / "world.xml"
    scene.write_text(_MJCF)
    toy = toy_robot()
    robots = [SimulatedRobot(name, toy) for name in ("dog", "rider", "arm")]
    model = compile_world(scene, robots).compile()
    # A keyframe was written for the world without its robots, so it no longer fits.
    assert model.nkey == 0

    def joints(body: str) -> list[int]:
        first, count = int(model.body(body).jntadr[0]), int(model.body(body).jntnum[0])
        return [int(model.jnt_type[joint]) for joint in range(first, first + count)]

    free, hinge = int(mujoco.mjtJoint.mjJNT_FREE), int(mujoco.mjtJoint.mjJNT_HINGE)
    assert joints("dog/base") == [free]
    # A robot riding an unjointed scene body frees that body, so the two move together.
    assert joints("cart") == [free]
    assert joints("rider/base") == []
    assert joints("arm/base") == [hinge]
