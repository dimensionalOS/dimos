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

import mujoco
import numpy as np
import pytest

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.mujoco import build_scene
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.modules.sim import SimConfig
from dimos.sim2.physics.mujoco import MujocoBackend

_ARM = """#usda 1.0
(
    defaultPrim = "arm"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "arm" {
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
        float physics:mass = 1
        def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            double size = 0.1
        }
        def Xform "hand" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
            float physics:mass = 1
            double3 xformOp:translate = (0, 0, 0.3)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
                double size = 0.1
            }
        }
    }
    def PhysicsFixedJoint "root" {
        rel physics:body1 = </arm/base>
    }
    def PhysicsRevoluteJoint "elbow" {
        uniform token physics:axis = "Z"
        rel physics:body0 = </arm/base>
        rel physics:body1 = </arm/base/hand>
        point3f physics:localPos0 = (0, 0, 0.3)
    }
    def PhysicsRevoluteJoint "wrist" {
        uniform token physics:axis = "X"
        rel physics:body0 = </arm/base>
        rel physics:body1 = </arm/base/hand>
        point3f physics:localPos0 = (0, 0, 0.3)
    }
    def MjcActuator "coarse" {
        rel mjc:target = </arm/elbow>
    }
    def MjcActuator "fine" {
        rel mjc:target = </arm/elbow>
    }
    def MjcActuator "twist" {
        rel mjc:target = </arm/wrist>
    }
    def MjcTendon "couple" {
        uniform token mjc:type = "fixed"
        rel mjc:path = [</arm/elbow>, </arm/wrist>]
        uniform double[] mjc:path:coef = [1, -1]
    }
}
"""


def test_renamed_joints_keep_their_tendon_and_actuators_sharing_a_joint_keep_their_names(
    mujoco_usd: None, tmp_path: Path
) -> None:
    scene = tmp_path / "arm.usda"
    scene.write_text(_ARM)
    model = build_scene(UsdModel.from_file(scene), 2_000_000).compile()
    assert model.ntendon == 1
    wrapped = [model.joint(int(model.wrap_objid[index])).name for index in range(model.nwrap)]
    assert wrapped == ["arm/elbow", "arm/wrist"]
    np.testing.assert_array_equal(model.wrap_prm[: model.nwrap], [1, -1])
    # Two actuators on one joint keep their own names; a sole driver takes its joint's.
    assert {model.actuator(index).name for index in range(model.nu)} == {
        "/arm/coarse",
        "/arm/fine",
        "arm/wrist",
    }


def test_a_scene_opened_by_a_relative_path_keeps_its_referenced_geometry(
    mujoco_usd: None, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "scenes").mkdir()
    (tmp_path / "scenes" / "crate.usda").write_text(
        '#usda 1.0\n(defaultPrim = "crate")\ndef Xform "crate" {\n'
        '    def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {\n'
        "        double size = 0.5\n    }\n}\n"
    )
    (tmp_path / "scenes" / "room.usda").write_text(
        '#usda 1.0\n(defaultPrim = "room")\ndef Xform "room" {\n'
        '    def Xform "crate" (prepend references = @./crate.usda@) {\n    }\n}\n'
    )
    (tmp_path / "elsewhere").mkdir()
    monkeypatch.chdir(tmp_path / "elsewhere")
    model = build_scene(UsdModel.from_file("../scenes/room.usda"), 2_000_000).compile()
    assert model.geom("/room/crate/box").type == mujoco.mjtGeom.mjGEOM_BOX


def test_a_joint_two_actuators_drive_takes_no_one_target(mujoco_usd: None, tmp_path: Path) -> None:
    scene = tmp_path / "arm.usda"
    scene.write_text(_ARM)
    backend = MujocoBackend()
    backend.load(UsdModel.from_file(scene), 2_000_000)
    target = [
        JointCommand(
            interface_name=interface,
            joint_names_length=1,
            joint_names=["arm/elbow"],
            values_length=1,
            values=[value],
        )
        for interface, value in (
            ("position", 0.1),
            ("velocity", 0),
            ("kp", 10),
            ("kd", 1),
            ("effort", 0),
        )
    ]
    with pytest.raises(ValueError, match="several actuators"):
        backend.apply_action(target, [])


def test_an_offline_world_opened_by_a_relative_path_keeps_its_referenced_geometry(
    mujoco_usd: None, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "scenes").mkdir()
    (tmp_path / "scenes" / "crate.usda").write_text(
        '#usda 1.0\n(defaultPrim = "crate")\n'
        'def Xform "crate" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {\n'
        '    def Cube "box" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {\n'
        "        double size = 0.5\n    }\n}\n"
    )
    (tmp_path / "scenes" / "room.usda").write_text(
        '#usda 1.0\n(defaultPrim = "room")\ndef Xform "room" {\n'
        '    def Xform "crate" (prepend references = @./crate.usda@) {\n    }\n}\n'
    )
    (tmp_path / "elsewhere").mkdir()
    monkeypatch.chdir(tmp_path / "elsewhere")
    backend = MujocoBackend()
    backend.load(UsdModel.from_file("../scenes/room.usda"), 2_000_000)
    assert backend.model.ngeom >= 1


@pytest.mark.self_hosted
@pytest.mark.parametrize("kinematic", [False, True], ids=["physics", "sensors"])
def test_referenced_and_inherited_spawn_guides_are_left_out(mujoco_usd, tmp_path, kinematic):
    # A spawn point from a referenced layer, and one whose volume takes guide purpose from its spawn point.
    (tmp_path / "spots.usda").write_text("""#usda 1.0
(defaultPrim = "spots")
def Xform "spots" {
    def Xform "referenced" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        def Cube "volume" {
            uniform token purpose = "guide"
            double size = 1
        }
    }
    def Xform "inherited" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        uniform token purpose = "guide"
        def Cube "volume" {
            double size = 1
        }
    }
}
""")
    source = tmp_path / "world.usda"
    source.write_text("""#usda 1.0
(defaultPrim = "world")
def Xform "world" {
    def Cube "floor" {
        double size = 1
    }
    def Xform "spots" (prepend references = @spots.usda@</spots>) {
    }
}
""")
    model = UsdModel.from_file(source)
    spec = (
        build_optical_scene(model)
        if kinematic
        else build_scene(model, SimConfig.model_fields["dt_ns"].default)
    )
    names = [geom.name for geom in spec.geoms]
    assert len(names) == 1
    assert names[0].endswith("/floor")


@pytest.mark.parametrize("dt_ns", [0, -2_000_000])
def test_a_scene_only_steps_forward_in_time(mujoco_usd: None, world: UsdModel, dt_ns: int) -> None:
    with pytest.raises(ValueError, match="dt must be positive"):
        build_scene(world, dt_ns)
