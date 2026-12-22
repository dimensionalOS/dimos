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

"""Small four-wheel delivery rover for a sidewalk-scale Sim2 example."""

import math

from dimos.robot.assets.model import UsdModel
from dimos.sim2.physics.drives import usd_with_mjc_servos
from dimos.utils.usd_utils.pxr import Prim, Vector, load_pxr

RADIUS = 0.17
TRACK = 0.63
WHEELBASE = 0.62
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")
BASE = "/world/chassis"
KD = 12.0

ORANGE = (1.0, 0.28, 0.035)
CREAM = (0.985, 0.935, 0.79)
GRAPHITE = (0.14, 0.17, 0.19)
TIRE = (0.065, 0.071, 0.078)
GLASS = (0.068, 0.127, 0.158)


def scene(position: Vector, yaw: float) -> UsdModel:
    """Place the axle midpoint at position (m), yaw in radians from +X toward +Y."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    geom, physics = pxr.UsdGeom, pxr.UsdPhysics
    geom.SetStageMetersPerUnit(stage, 1.0)
    geom.SetStageUpAxis(stage, "Z")
    stage.SetDefaultPrim(geom.Xform.Define(stage, "/world").GetPrim())

    def body(path: str, offset: Vector, kg: float, inertia: Vector, height: float = 0) -> Prim:
        frame = geom.Xform.Define(stage, path)
        frame.AddTranslateOp().Set(offset)
        physics.RigidBodyAPI.Apply(frame.GetPrim())
        mass = physics.MassAPI.Apply(frame.GetPrim())
        mass.CreateMassAttr(kg)
        mass.CreateCenterOfMassAttr((0, 0, height))
        mass.CreateDiagonalInertiaAttr(inertia)
        mass.CreatePrincipalAxesAttr(pxr.Gf.Quatf(1))
        return frame

    def box(name: str, offset: Vector, size: Vector, color: Vector, *, solid: bool = False) -> None:
        part = geom.Cube.Define(stage, f"{BASE}/{name}")
        part.CreateSizeAttr(1.0)
        part.AddTranslateOp().Set(offset)
        part.AddScaleOp().Set(size)
        part.CreateDisplayColorAttr([color])
        if solid:
            physics.CollisionAPI.Apply(part.GetPrim())

    def cylinder(
        name: str,
        offset: Vector,
        radius: float,
        height: float,
        axis: str,
        color: Vector,
        *,
        solid: bool = False,
    ) -> None:
        part = geom.Cylinder.Define(stage, f"{BASE}/{name}")
        part.CreateRadiusAttr(radius)
        part.CreateHeightAttr(height)
        part.CreateAxisAttr(axis)
        part.AddTranslateOp().Set(offset)
        part.CreateDisplayColorAttr([color])
        if solid:
            physics.CollisionAPI.Apply(part.GetPrim())

    chassis = body(BASE, position, 28.0, (1.36, 2.4, 2.5), 0.12)
    chassis.AddRotateZOp().Set(math.degrees(yaw))
    box("battery", (0, 0, 0.04), (0.88, 0.50, 0.2), GRAPHITE, solid=True)
    box("bumper", (0, 0, 0.16), (1.00, 0.51, 0.08), TIRE, solid=True)
    box("hold", (0, 0, 0.34), (0.91, 0.58, 0.28), ORANGE, solid=True)
    box("gasket", (0, 0, 0.48), (0.91, 0.58, 0.018), GRAPHITE)
    box("lid", (0, 0, 0.512), (0.92, 0.59, 0.052), CREAM, solid=True)
    # The mast and the stereo head have their own impact surfaces. The lenses,
    # reflectors, trim and hubcaps are cosmetic and share their parent's pose.
    cylinder("collar", (0.36, 0, 0.553), 0.064, 0.03, "Z", GRAPHITE)
    cylinder("mast", (0.36, 0, 0.652), 0.029, 0.228, "Z", GRAPHITE, solid=True)
    cylinder("cuff", (0.36, 0, 0.713), 0.033, 0.028, "Z", ORANGE)
    box("head", (0.36, 0, 0.791), (0.142, 0.36, 0.104), CREAM, solid=True)
    box("visor", (0.431, 0, 0.788), (0.014, 0.342, 0.085), GLASS)
    cylinder("lidar", (0.36, 0, 0.879), 0.059, 0.072, "Z", GLASS, solid=True)
    cylinder("beacon", (0.36, 0, 0.909), 0.061, 0.018, "Z", ORANGE)
    for sign, side_name in ((1, "left"), (-1, "right")):
        cylinder(f"{side_name}_lens_ring", (0.44, sign * 0.115, 0.79), 0.033, 0.012, "X", GRAPHITE)
        cylinder(
            f"{side_name}_lens", (0.447, sign * 0.115, 0.79), 0.021, 0.008, "X", (0.05, 0.22, 0.28)
        )
        box(f"{side_name}_headlight", (0.50, sign * 0.16, 0.155), (0.01, 0.125, 0.038), CREAM)
        box(
            f"{side_name}_brakelight",
            (-0.50, sign * 0.16, 0.155),
            (0.01, 0.125, 0.038),
            (0.94, 0.056, 0.029),
        )
        box(f"{side_name}_reflector", (0, sign * 0.291, 0.236), (0.84, 0.004, 0.018), CREAM)
        box(f"{side_name}_latch", (-0.36, sign * 0.294, 0.475), (0.06, 0.015, 0.082), GRAPHITE)

    for wheel, x, side in zip(WHEELS, (1, 1, -1, -1), (1, -1, 1, -1), strict=True):
        hub = (x * WHEELBASE / 2, side * TRACK / 2, 0.0)
        body(f"{BASE}/{wheel}", hub, 2.2, (0.018, 0.032, 0.018))
        cylinder(f"{wheel}/tire", (0, 0, 0), RADIUS, 0.088, "Y", TIRE, solid=True)
        cylinder(f"{wheel}/rim", (0, side * 0.044, 0), 0.111, 0.006, "Y", CREAM)
        cylinder(f"{wheel}/hub", (0, side * 0.047, 0), 0.064, 0.006, "Y", GRAPHITE)
        box(f"{wheel}/index", (0.085, side * 0.047, 0), (0.036, 0.005, 0.018), ORANGE)
        joint = physics.RevoluteJoint.Define(stage, f"/world/{wheel}")
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([BASE])
        joint.CreateBody1Rel().SetTargets([f"{BASE}/{wheel}"])
        joint.CreateLocalPos0Attr(hub)
        joint.CreateLocalPos1Attr((0, 0, 0))
        motor = physics.DriveAPI.Apply(joint.GetPrim(), "angular")
        motor.CreateStiffnessAttr(0)
        motor.CreateDampingAttr(KD)
        motor.CreateMaxForceAttr(22)
    return UsdModel.from_layer(usd_with_mjc_servos(stage.GetRootLayer().ExportToString()))
