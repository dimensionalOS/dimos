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


import mujoco
import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.scene import LOGISTICS
from dimos.simulation.sim_world.body import COLLISION_GROUP, SCENE_VISUAL_GROUP

_VISUAL_AND_COLLIDER_SCENE = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "wall" {
        double size = 1
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Cube "collider_box" (prepend apiSchemas = ["PhysicsCollisionAPI", "MjcCollisionAPI"]) {
        double size = 1
        double3 xformOp:translate = (3, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        custom int mjc:group = 3
    }
}
""")


@pytest.mark.parametrize(
    ("cast_group", "hits_wall", "hits_collider"),
    [(SCENE_VISUAL_GROUP, True, False), (COLLISION_GROUP, False, True)],
)
def test_cast_group_selects_visuals_or_colliders(
    mujoco_usd: None, cast_group: int, hits_wall: bool, hits_collider: bool
) -> None:
    model = build_optical_scene(_VISUAL_AND_COLLIDER_SCENE, cast_group=cast_group).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    shown = np.zeros(len(mujoco.MjvOption().geomgroup), dtype=np.uint8)
    shown[cast_group] = 1
    for direction, expect_hit in (
        (np.array([0.0, 1.0, 0.0]), hits_wall),
        (np.array([1.0, 0.0, 0.0]), hits_collider),
    ):
        distance = mujoco.mj_ray(
            model, data, np.zeros(3), direction, shown, 1, -1, np.empty(1, dtype=np.int32)
        )
        assert (distance > 0) == expect_hit


def test_collider_cast_sees_ground_heightfield_tiles(mujoco_usd: None) -> None:
    """ColliderPolicy's ground tiles are a custom USD convention MuJoCo's reader skips; build_optical_scene must add them itself, as compile_world does for physics."""
    from dimos.sim2.heightfield import author_heightfield
    from dimos.utils.usd_utils.pxr import load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    world = pxr.UsdGeom.Xform.Define(stage, "/world")
    stage.SetDefaultPrim(world.GetPrim())
    author_heightfield(stage, "/world/ground", (0.0, 0.0), 1.0, np.zeros((3, 3)), 1.0)
    scene = UsdModel.from_layer(str(stage.GetRootLayer().ExportToString()))

    model = build_optical_scene(scene, cast_group=COLLISION_GROUP).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    shown = np.zeros(len(mujoco.MjvOption().geomgroup), dtype=np.uint8)
    shown[COLLISION_GROUP] = 1
    hit = np.empty(1, dtype=np.int32)
    distance = mujoco.mj_ray(
        model, data, np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.0]), shown, 1, -1, hit
    )
    assert distance > 0


def test_the_optical_scene_omits_spawn_guides(mujoco_usd: None) -> None:
    model = build_optical_scene(UsdModel.from_file(LOGISTICS)).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # The logistics spawn volume surrounds this point. The first return is the north wall.
    distance = mujoco.mj_ray(
        model,
        data,
        np.array([0.0, 0.0, 0.5]),
        np.array([0.0, 1.0, 0.0]),
        None,
        1,
        -1,
        np.empty(1, dtype=np.int32),
    )
    assert distance == pytest.approx(4.9)


def test_a_hidden_hull_that_is_its_own_body_stays_posable_and_unseen(mujoco_usd: None) -> None:
    scene = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "world"; metersPerUnit = 1; upAxis = "Z")
def Xform "world" {
    def Cube "hull" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {
        double size = 1
        double3 xformOp:translate = (2, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        token visibility = "invisible"
    }
}
""")
    geometry = MujocoGeometry(build_optical_scene(scene).compile(), 0)
    geometry.select_surfaces()
    model = geometry.model
    assert any(name.endswith("hull") for name in geometry.body_ids)
    mujoco.mj_forward(model, geometry.data)
    hit = np.array([-1], dtype=np.int32)
    shown = mujoco.MjvOption().geomgroup.astype(np.uint8)
    distance = mujoco.mj_ray(
        model, geometry.data, np.zeros(3), np.array([1.0, 0, 0]), shown, 1, -1, hit
    )
    assert hit[0] == -1 and distance == -1
