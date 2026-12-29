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

"""The G1 desk asset and the sensor mounts it exposes."""

from pydantic import Field

from dimos.hardware.hardware_module import Mounts
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.hardware import SimHardwareConfig, SimHardwareModule
from dimos.sim2.scene import layer_file
from dimos.utils.data import LfsPath
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

PELVIS = "world/g1_29dof_rev_1_0/Geometry/pelvis"
TORSO = PELVIS + "/waist_yaw_link/waist_roll_link/torso_link"


def skeleton_scene(scene: UsdModel) -> UsdModel:
    """The scene with each authored mesh array moved to a content-addressed sidecar (the input may be read-only), for HardwareModule."""
    pxr = load_pxr()
    layer = layer_from(pxr, scene.usd, "scene skeleton", scene.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    for prim in list(stage.Traverse()):
        if not prim.IsA(pxr.UsdGeom.Mesh):
            continue
        spec = layer.GetPrimAtPath(prim.GetPath())
        if not spec:
            continue
        arrays = [
            field
            for field in spec.attributes.values()
            if field.typeName.isArray
            and (
                field.name
                in {
                    "points",
                    "faceVertexCounts",
                    "faceVertexIndices",
                    "normals",
                    "holeIndices",
                    "cornerIndices",
                    "cornerSharpnesses",
                    "creaseLengths",
                    "creaseIndices",
                    "creaseSharpnesses",
                }
                or field.name.startswith("primvars:st")
            )
        ]
        if not arrays:
            continue
        mesh = pxr.Usd.Stage.CreateInMemory()
        target = pxr.UsdGeom.Mesh.Define(mesh, "/Mesh").GetPrim()
        mesh.SetDefaultPrim(target)
        for field in arrays:
            pxr.Sdf.CopySpec(
                layer, field.path, mesh.GetRootLayer(), target.GetPath().AppendProperty(field.name)
            )
            spec.RemoveProperty(field)
        path = layer_file(str(mesh.GetRootLayer().ExportToString()), "mesh")
        prim.GetReferences().AddReference(str(path))
    return UsdModel.from_layer(str(layer.ExportToString()), scene.source_path).with_hashes()


def desk_model() -> UsdModel:
    """Materialize mesh sidecars only for a deployment that selected this scene."""
    return skeleton_scene(
        UsdModel.from_file(LfsPath("c21c92f4d76f2327ead5d01a98b1bca1/sim2_g1_usd/world.usda"))
    )


class G1DeskConfig(SimHardwareConfig):
    usd: UsdModel = Field(default_factory=desk_model)


class G1Desk(SimHardwareModule):
    config: G1DeskConfig
    mounts = Mounts(PELVIS + "/imu_mount", TORSO + "/camera_mount", TORSO + "/lidar_mount")
