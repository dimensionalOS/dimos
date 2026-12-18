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

"""Write data/openyam_usd (openyam.usda and meshes/*.usdc) from dim_description's OpenYAM MJCF, to publish with bin/data-push: python -m dimos.packages.openyam_sim.make_usd"""

from pathlib import Path
import shutil
import tempfile

import mujoco

from dimos.robot.assets.model import UsdModel
from dimos.robot.manipulators.openyam.config import (
    OPENYAM,
    OPENYAM_FINGER_JOINTS,
    OPENYAM_HOME_JOINTS,
    OPENYAM_KD,
    OPENYAM_KP,
    OPENYAM_PACKAGE,
)
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS

ASSETS = Path("data") / "openyam_usd"
MJCF = OPENYAM_PACKAGE / "openyam_single.mjcf.xml"
ROOT = "/OpenYAM"
# dim_description's joint names -> the names the real arm's joint_state carries.
JOINT_NAMES = {
    **{f"arm_joint_{i}": name for i, name in enumerate(OPENYAM_ARM_JOINTS, start=1)},
    "hand_finger_joint1": OPENYAM_FINGER_JOINTS[0],
    "hand_finger_joint2": OPENYAM_FINGER_JOINTS[1],
}
# The jaw's servo (N/m, N s/m): the real jaw is a current-limited motor with no position gains, so these just close it in a few tens of ms without ringing on a 0.03 kg finger.
JAW_KP, JAW_KD = 100.0, 3.0
VISUAL_GROUP = 2
# The MJCF's world, not the robot: a robot's USD holds only the robot.
SCENE_PRIMS = ("PhysicsScene", "sun", "Keyframes")
# What makes a Mesh heavy: these go to its own .usdc, the rest (bindings, collision) stays here.
HEAVY_ATTRIBUTES = (
    "points",
    "faceVertexCounts",
    "faceVertexIndices",
    "normals",
    "primvars:normals",
    "primvars:normals:indices",
    "primvars:st",
    "primvars:st:indices",
)


def openyam_spec() -> mujoco.MjSpec:
    """The MJCF renamed to the real arm's joints, standing on its mount plate, with a servo on each driven joint."""
    spec = mujoco.MjSpec.from_file(str(MJCF))
    spec.modelname = ROOT.strip("/")
    spec.compiler.meshdir = str(OPENYAM_PACKAGE / "meshes")
    for joint in spec.joints:
        joint.name = JOINT_NAMES[joint.name]
    for equality in spec.equalities:
        equality.name1, equality.name2 = JOINT_NAMES[equality.name1], JOINT_NAMES[equality.name2]
    for name in [*OPENYAM_ARM_JOINTS, OPENYAM_FINGER_JOINTS[0]]:
        spec.add_actuator(
            name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT
        ).set_to_position(kp=1.0)
    return spec


def drives() -> dict[str, tuple[float, float, float]]:
    """Each driven joint's (kp, kd, target): the real arm's gains, held at its home posture with its jaw closed."""
    closed = OPENYAM.gripper_travel()[OPENYAM_FINGER_JOINTS[0]][0]
    arm = zip(OPENYAM_ARM_JOINTS, OPENYAM_KP, OPENYAM_KD, OPENYAM_HOME_JOINTS, strict=True)
    return {
        **{name: (kp, kd, home) for name, kp, kd, home in arm},
        OPENYAM_FINGER_JOINTS[0]: (JAW_KP, JAW_KD, closed),
    }


def main() -> None:
    import mujoco._usd
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    mujoco._usd.register_plugins()
    with tempfile.TemporaryDirectory() as scratch:
        converted = Path(scratch) / "openyam.xml"
        converted.write_text(openyam_spec().to_xml())
        layer = Usd.Stage.Open(str(converted)).Flatten()
    layer.documentation = (
        "Converted from dim_description's openyam_single.mjcf.xml by "
        "dimos/packages/openyam_sim/assets/make_usd.py."
    )
    for name in SCENE_PRIMS:
        if layer.GetPrimAtPath(f"{ROOT}/{name}"):
            _remove(layer, f"{ROOT}/{name}")
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath(ROOT))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    joints = {prim.GetName(): prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Joint)}
    for joint, (kp, kd, target) in drives().items():
        prim = joints[joint]
        kind = "linear" if prim.IsA(UsdPhysics.PrismaticJoint) else "angular"
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        drive.CreateStiffnessAttr(kp)
        drive.CreateDampingAttr(kd)
        drive.CreateTargetPositionAttr(target)
    # The MJCF's jaw mimic (its second finger follows the first), which the MJCF reader drops: MuJoCo's USD reader makes it a joint equality again.
    follower = joints[OPENYAM_FINGER_JOINTS[1]]
    follower.AddAppliedSchema("NewtonMimicAPI")
    follower.CreateRelationship("newton:mimicJoint").SetTargets(
        [joints[OPENYAM_FINGER_JOINTS[0]].GetPath()]
    )
    follower.CreateAttribute("newton:mimicCoef0", Sdf.ValueTypeNames.Float).Set(0.0)
    follower.CreateAttribute("newton:mimicCoef1", Sdf.ValueTypeNames.Float).Set(1.0)

    # The MJCF's visual meshes (group 2) collide with nothing, which the MJCF reader drops; its collision meshes are group 3.
    for prim in stage.Traverse():
        group = prim.GetAttribute("mjc:group")
        if group and group.Get() == VISUAL_GROUP:
            UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(False)

    # Its collision meshes overlap where they join (the base welded to its mount and link 1, the two fingers), which MuJoCo's parent-child filter misses, so the arm collides with the world, not itself.
    articulation = stage.GetPrimAtPath(f"{ROOT}/base")
    articulation.AddAppliedSchema("NewtonArticulationRootAPI")
    articulation.CreateAttribute("newton:selfCollisionEnabled", Sdf.ValueTypeNames.Bool).Set(False)

    # It stands on its mount: the lowest point of its base's own geometry on the mount's plane.
    base = UsdGeom.Xformable(articulation)
    shapes = [
        p
        for p in Usd.PrimRange(articulation)
        if p.IsA(UsdGeom.Mesh) and p.GetParent().GetParent() == articulation
    ]
    bounds = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
    )
    lowest = min(
        bounds.ComputeWorldBound(shape).ComputeAlignedRange().GetMin()[2] for shape in shapes
    )
    translate = next(
        op for op in base.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate
    )
    x, y, z = translate.Get()
    translate.Set(type(translate.Get())(x, y, z - lowest))

    meshes = ASSETS / "meshes"
    shutil.rmtree(meshes, ignore_errors=True)
    meshes.mkdir(parents=True)
    for prim in [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]:
        # The mesh's geom names it: .../arm_link_2/arm_link_2_collision/Mesh -> arm_link_2_collision.
        name = prim.GetParent().GetName()
        _move_out(layer, prim.GetPath(), meshes / f"{name}.usdc", f"meshes/{name}.usdc")
    if layer.GetPrimAtPath(f"{ROOT}/MeshSources"):
        _remove(layer, f"{ROOT}/MeshSources")

    usda = ASSETS / "openyam.usda"
    layer.Export(str(usda))
    usda.write_text(UsdModel.from_file(usda).with_hashes().usd.rstrip("\n") + "\n")


def _move_out(layer, path, file: Path, reference: str) -> None:  # type: ignore[no-untyped-def]
    from pxr import Sdf

    spec = layer.GetPrimAtPath(path)
    mesh = Sdf.Layer.CreateNew(str(file))
    Sdf.CreatePrimInLayer(mesh, "/Mesh").specifier = Sdf.SpecifierDef
    mesh.GetPrimAtPath("/Mesh").typeName = "Mesh"
    mesh.defaultPrim = "Mesh"
    for name in HEAVY_ATTRIBUTES:
        if name in spec.attributes:
            Sdf.CopySpec(layer, path.AppendProperty(name), mesh, Sdf.Path(f"/Mesh.{name}"))
            spec.RemoveProperty(spec.attributes[name])
    mesh.Save()
    spec.referenceList.prependedItems.append(Sdf.Reference(reference))


def _remove(layer, path: str) -> None:  # type: ignore[no-untyped-def]
    from pxr import Sdf

    edit = Sdf.BatchNamespaceEdit()
    edit.Add(Sdf.NamespaceEdit.Remove(path))
    layer.Apply(edit)


if __name__ == "__main__":
    main()
