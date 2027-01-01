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

import math

import pytest

pytest.importorskip("pxr")


from dimos.sim2.physics.drives import usd_drives, usd_with_mjc_servos
from dimos.utils.usd_utils.pxr import frame_name, layer_from, load_pxr

_DRIVEN_USDA = """#usda 1.0
(
    defaultPrim = "arm"
)
def Xform "arm" {
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "hand" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
            def PhysicsRevoluteJoint "elbow" (prepend apiSchemas = ["PhysicsDriveAPI:angular"]) {
                float drive:angular:physics:damping = 2
                float drive:angular:physics:stiffness = 40
                float drive:angular:physics:targetPosition = 0.25
                uniform token physics:axis = "Z"
                rel physics:body0 = </arm/base>
                rel physics:body1 = </arm/base/hand>
            }
            def PhysicsPrismaticJoint "rail" (prepend apiSchemas = ["PhysicsDriveAPI:linear"]) {
                float drive:linear:physics:damping = 0.5
                float drive:linear:physics:stiffness = 12
                float drive:linear:physics:targetPosition = 0.03
                uniform token physics:axis = "X"
                rel physics:body0 = </arm/base>
                rel physics:body1 = </arm/base/hand>
            }
            def PhysicsRevoluteJoint "idler" {
                uniform token physics:axis = "Z"
                rel physics:body0 = </arm/base>
                rel physics:body1 = </arm/base/hand>
            }
        }
    }
}
"""


def test_each_driven_joint_reads_back_its_gains_by_the_kind_of_drive_it_has() -> None:
    # A linear drive lives under a different schema instance, so the kind has to be guessed right.
    assert usd_drives(_DRIVEN_USDA, key=frame_name) == {
        "elbow": pytest.approx((40.0, 2.0, math.radians(0.25), 0.0)),
        "rail": pytest.approx((12.0, 0.5, 0.03, 0.0)),
    }


def test_a_usd_drive_becomes_a_mujoco_servo_and_an_undriven_joint_stays_a_motor() -> None:
    actuated = (
        _DRIVEN_USDA.rstrip()[: -len("}")]
        + 'def Scope "Physics" {\n    def MjcActuator "elbow" {\n'
        + "        rel mjc:target = </arm/base/hand/elbow>\n    }\n}\n}\n"
    )
    # MuJoCo ignores DriveAPI, so the gains have to be restated in its own attributes.
    pxr = load_pxr()
    layer = pxr.Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd_with_mjc_servos(actuated))
    stage = pxr.Usd.Stage.Open(layer)
    actuator = stage.GetPrimAtPath("/arm/Physics/elbow")
    assert str(actuator.GetAttribute("mjc:biasType").Get()) == "affine"
    assert list(actuator.GetAttribute("mjc:gainPrm").Get())[:1] == pytest.approx([40.0])
    assert list(actuator.GetAttribute("mjc:biasPrm").Get())[1:3] == pytest.approx([-40.0, -2.0])

    plain = "\n".join(line for line in actuated.splitlines() if "drive:" not in line)
    plain = plain.replace(' (prepend apiSchemas = ["PhysicsDriveAPI:angular"])', "")
    assert usd_with_mjc_servos(plain) is plain


def test_standard_usd_drives_create_force_limited_actuators_once() -> None:
    description = _DRIVEN_USDA.replace(
        "float drive:linear:physics:damping = 0.5",
        "float drive:linear:physics:damping = 0.5\n                float drive:linear:physics:maxForce = 20",
    )
    converted = usd_with_mjc_servos(usd_with_mjc_servos(description))
    pxr = load_pxr()
    layer = pxr.Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(converted)
    stage = pxr.Usd.Stage.Open(layer)
    actuators = {
        str(prim.GetRelationship("mjc:target").GetTargets()[0]): prim
        for prim in stage.Traverse()
        if prim.GetTypeName() == "MjcActuator"
    }
    assert set(actuators) == {"/arm/base/hand/elbow", "/arm/base/hand/rail"}
    rail = actuators["/arm/base/hand/rail"]
    assert rail.GetAttribute("mjc:forceLimited").Get() == "true"
    assert rail.GetAttribute("mjc:forceRange:min").Get() == -20
    assert rail.GetAttribute("mjc:forceRange:max").Get() == 20


def test_composed_drives_do_not_leak_between_equal_joint_names() -> None:
    pxr = load_pxr()

    def arm(name: str, stiffness: int) -> str:
        return f'''def Xform "{name}" {{
            def PhysicsRevoluteJoint "elbow" (prepend apiSchemas = ["PhysicsDriveAPI:angular"]) {{
                float drive:angular:physics:stiffness = {stiffness}
                float drive:angular:physics:targetPosition = 90
            }}
        }}'''

    text = (
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        + arm("a", 3)
        + "\n"
        + arm("b", 7)
        + "\n}"
    )
    drives = usd_drives(text)
    assert drives == {
        "world/a/elbow": (3, 0, math.pi / 2, 0),
        "world/b/elbow": (7, 0, math.pi / 2, 0),
    }
    with pytest.raises(ValueError, match="ambiguous"):
        usd_drives(text, key=frame_name)
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd_with_mjc_servos(text), "pair", None))
    actual = {
        str(prim.GetRelationship("mjc:target").GetTargets()[0]): prim.GetAttribute(
            "mjc:gainPrm"
        ).Get()[0]
        for prim in stage.Traverse()
        if prim.GetTypeName() == "MjcActuator"
    }
    assert actual == {"/world/a/elbow": 3.0, "/world/b/elbow": 7.0}


def _servos(usd: str) -> dict[str, tuple[list[float], list[float]]]:
    """Each converted actuator's (gainPrm, biasPrm) by the joint it drives."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd_with_mjc_servos(usd), "servos", None))
    return {
        str(prim.GetRelationship("mjc:target").GetTargets()[0]): (
            list(prim.GetAttribute("mjc:gainPrm").Get()),
            list(prim.GetAttribute("mjc:biasPrm").Get()),
        )
        for prim in stage.Traverse()
        if prim.GetTypeName() == "MjcActuator"
    }


def test_a_damping_only_velocity_drive_keeps_its_target_velocity_and_becomes_a_servo() -> None:
    description = _DRIVEN_USDA.replace(
        "float drive:angular:physics:stiffness = 40\n                float drive:angular:physics:targetPosition = 0.25",
        "float drive:angular:physics:targetVelocity = 90",
    )
    damping = 2.0
    assert usd_drives(description, key=frame_name)["elbow"] == pytest.approx(
        (0.0, damping, 0.0, math.pi / 2)
    )
    gain, bias = _servos(description)["/arm/base/hand/elbow"]
    assert gain[:1] == pytest.approx([damping])
    assert bias[1:3] == pytest.approx([0.0, -damping])


def test_a_drive_allowed_no_force_gets_no_actuator() -> None:
    description = _DRIVEN_USDA.replace(
        "float drive:linear:physics:damping = 0.5",
        "float drive:linear:physics:damping = 0.5\n                float drive:linear:physics:maxForce = 0",
    )
    assert set(_servos(description)) == {"/arm/base/hand/elbow"}
