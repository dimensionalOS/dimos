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
import numpy as np
import pytest

from dimos.msgs.raw.geometry_msgs.Point import Point
from dimos.msgs.raw.geometry_msgs.Pose import Pose
from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.raw.world_msgs.BodyState import BodyState
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.physics.backend.mujoco.world import build_scene
from dimos.sim2.projection import property_row
from dimos.sim2.sensors.geometry.mujoco import build_sensor_scene
from dimos.sim2.sensors.geometry.query import MujocoGeometry
from dimos.sim2.state import model_revision


def test_typed_pose_rows_follow_numeric_ids_instead_of_wire_order():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="left" mocap="true"/><body name="right" mocap="true"/></worldbody></mujoco>'
    )
    revision = model_revision("test")
    geometry = MujocoGeometry(model, revision)
    bodies = [
        BodyState(entity_id=identity, pose=Pose(position=Point(x=x), orientation=Quaternion(w=1)))
        for identity, x in ((17, 2.0), (3, 1.0))
    ]
    state = WorldState(
        model_revision=revision,
        bodies_length=len(bodies),
        bodies=bodies,
        cbor_observations_length=2,
        cbor_observations=[property_row(3, "path", "left"), property_row(17, "path", "right")],
    )
    geometry.set_poses(WorldState.lcm_decode(state.lcm_encode()))
    np.testing.assert_array_equal(geometry.data.mocap_pos[:, 0], [1.0, 2.0])
    bodies[0].entity_id = 4
    with pytest.raises(ValueError, match="resolved scene"):
        geometry.set_poses(state)


def test_optical_rays_skip_authored_hidden_collision_geometry():
    model = mujoco.MjModel.from_xml_string(
        "<mujoco><worldbody>"
        '<geom name="visible" type="sphere" size=".1" pos="2 0 0"/>'
        '<geom name="hidden" type="sphere" size=".2" pos="1 0 0" group="3"/>'
        '<geom name="decoration" type="sphere" size=".1" pos="0 2 0" contype="0" conaffinity="0"/>'
        "</worldbody></mujoco>"
    )
    geometry = MujocoGeometry(model, model_revision("test"))
    geometry.select_surfaces()
    mujoco.mj_forward(model, geometry.data)
    hit = np.array([-1], dtype=np.int32)
    distance = mujoco.mj_ray(
        model,
        geometry.data,
        np.zeros(3),
        np.array([1.0, 0, 0]),
        np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8),
        1,
        -1,
        hit,
    )
    assert hit[0] == model.geom("visible").id
    assert distance == pytest.approx(1.9)


@pytest.mark.self_hosted
def test_hidden_referenced_shapes_remain_in_physics_but_not_optical_resources(mujoco_usd, tmp_path):
    (tmp_path / "geometry.usda").write_text("""#usda 1.0
(defaultPrim = "world")
def Xform "world" {
    def Cube "visible" {
        double size = 1
    }
    def Cube "hull" {
        double size = 1.1
    }
}
""")
    source = tmp_path / "world.usda"
    source.write_text("""#usda 1.0
(defaultPrim = "world")
def Xform "world" (prepend references = @geometry.usda@</world>) {
    over "hull" {
        token visibility = "invisible"
    }
}
""")
    world = UsdModel.from_file(source)
    physical = build_scene(world).compile()
    optical = build_sensor_scene(world).compile()
    assert physical.ngeom == 2
    assert optical.ngeom == 1
    assert optical.geom(0).name.endswith("/visible")


@pytest.mark.self_hosted
def test_kinematic_scene_omits_spawn_guides(mujoco_usd) -> None:
    model = build_sensor_scene(
        UsdModel.from_file(Path(__file__).parents[2] / "fixtures" / "logistics.usda")
    ).compile()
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


@pytest.mark.self_hosted
def test_instanced_articulated_body_becomes_independent_mocap_in_sensor_scene(
    mujoco_usd, tmp_path
) -> None:
    (tmp_path / "door.usda").write_text("""#usda 1.0
(defaultPrim = "door"
 upAxis = "Z"
 metersPerUnit = 1)
def Xform "door" {
    def Xform "frame" {
        def Cube "post" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double size = 0.2
        }
    }
    def Xform "leaf" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "panel" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double size = 0.4
        }
    }
    def PhysicsRevoluteJoint "hinge" {
        rel physics:body0 = </door/frame>
        rel physics:body1 = </door/leaf>
        uniform token physics:axis = "Z"
    }
}
""")
    source = tmp_path / "world.usda"
    source.write_text("""#usda 1.0
(defaultPrim = "world"
 upAxis = "Z"
 metersPerUnit = 1)
def Xform "world" {
    def Xform "entry" (
        instanceable = true
        prepend references = @door.usda@</door>
    ) {
    }
}
""")
    world = UsdModel.from_file(source)
    physical = build_scene(world).compile()
    optical = build_sensor_scene(world).compile()
    assert physical.njnt == 1
    assert optical.njnt == 0
    geometry = MujocoGeometry(optical, model_revision("instanced-door"))
    assert any(name.endswith("/leaf") for name in geometry.body_ids)
