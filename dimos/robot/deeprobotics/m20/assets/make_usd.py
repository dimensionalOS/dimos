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

"""Write m20.usda and meshes/*.usdc from the vendor MJCF: python -m dimos.robot.deeprobotics.m20.assets.make_usd"""

from pathlib import Path

from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import UsdModel
from dimos.robot.deeprobotics.m20.constants import (
    FRONT_CAMERA_XYZ_M,
    FRONT_LIDAR_XYZ_M,
    REAR_CAMERA_XYZ_M,
    REAR_LIDAR_XYZ_M,
)
from dimos.robot.deeprobotics.m20.model import M20_MJCF
from dimos.robot.deeprobotics.m20.sim2 import m20_drives

ASSETS = Path(__file__).parent
ROOT = "/M20"
BASE = f"{ROOT}/base_link"
# Each mount in base_link: (xyz, rotation), matching the frames the drivers and m20_sim use.
MOUNT_POSES = {
    "front_lidar": (FRONT_LIDAR_XYZ_M, Rotation.from_euler("ZY", (180, -90), degrees=True)),
    "rear_lidar": (REAR_LIDAR_XYZ_M, Rotation.from_euler("y", -90, degrees=True)),
    "front_camera": (FRONT_CAMERA_XYZ_M, Rotation.identity()),
    "rear_camera": (REAR_CAMERA_XYZ_M, Rotation.from_euler("z", 180, degrees=True)),
}
# The MJCF's world, not the robot: a robot's USD holds only the robot.
SCENE_PRIMS = (
    "PhysicsScene",
    "floor",
    "PhysicsMaterials",
    "Light",
    "Materials/MatPlane",
    "Keyframes",
)
# What makes a Mesh heavy: these go to its own .usdc, the rest (bindings, collision) stays here.
HEAVY_ATTRIBUTES = (
    "points",
    "faceVertexCounts",
    "faceVertexIndices",
    "normals",
    "primvars:normals",
    "primvars:normals:indices",
)


def main() -> None:
    import mujoco._usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    mujoco._usd.register_plugins()
    layer = Usd.Stage.Open(str(M20_MJCF)).Flatten()
    layer.documentation = (
        "Converted from the vendor M20.xml by dimos/robot/deeprobotics/m20/assets/make_usd.py."
    )
    for name in SCENE_PRIMS:
        if layer.GetPrimAtPath(f"{ROOT}/{name}"):
            _remove(layer, f"{ROOT}/{name}")
    stage = Usd.Stage.Open(layer)
    stage.SetDefaultPrim(stage.GetPrimAtPath(ROOT))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)

    for name, (xyz, rotation) in MOUNT_POSES.items():
        mount = UsdGeom.Xform.Define(stage, f"{BASE}/{name}")
        mount.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        x, y, z, w = (round(float(c), 9) for c in rotation.as_quat())
        mount.AddOrientOp().Set(Gf.Quatf(w, x, y, z))

    for joint, (kp, kd, target) in m20_drives().items():
        prim = next(p for p in stage.Traverse() if p.GetName() == joint and p.IsA(UsdPhysics.Joint))
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        drive.CreateStiffnessAttr(kp)
        drive.CreateDampingAttr(kd)
        drive.CreateTargetPositionAttr(target)

    meshes = ASSETS / "meshes"
    meshes.mkdir(exist_ok=True)
    for prim in [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]:
        # The mesh's body names it: .../fl_knee/fl_knee/Mesh -> fl_knee.
        name = prim.GetParent().GetName()
        _move_out(layer, prim.GetPath(), meshes / f"{name}.usdc", f"meshes/{name}.usdc")
    if layer.GetPrimAtPath(f"{ROOT}/MeshSources"):
        _remove(layer, f"{ROOT}/MeshSources")

    usda = ASSETS / "m20.usda"
    layer.Export(str(usda))
    usda.write_text(UsdModel.from_file(usda).with_hashes().usd)


def _move_out(layer, path, file: Path, reference: str) -> None:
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


def _remove(layer, path: str) -> None:
    from pxr import Sdf

    edit = Sdf.BatchNamespaceEdit()
    edit.Add(Sdf.NamespaceEdit.Remove(path))
    layer.Apply(edit)


if __name__ == "__main__":
    main()
