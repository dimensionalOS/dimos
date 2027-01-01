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

"""The G1 desk asset and the sensor mounts it exposes."""

from functools import cached_property
from typing import Any

from pydantic import Field

from dimos.core.stream import In
from dimos.hardware.hardware_module import HardwareModule, HardwareModuleConfig, Mounts
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import joint_paths
from dimos.sim2.scene import layer_file
from dimos.sim2.state import EntityIds, wall_time_ns
from dimos.utils.data import LfsPath
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

BOX = "world/box_mount/box/box_box"
PELVIS = "world/g1_29dof_rev_1_0/Geometry/pelvis"
TORSO = PELVIS + "/waist_yaw_link/waist_roll_link/torso_link"


def desk_model() -> UsdModel:
    """The packaged desk has inline geometry. Serve its meshes as separate, hashed USD files."""
    scene = UsdModel.from_file(LfsPath("c21c92f4d76f2327ead5d01a98b1bca1/sim2_g1_usd/world.usda"))
    pxr = load_pxr()
    layer = layer_from(pxr, scene.usd, "G1 desk", scene.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    desk = stage.GetPrimAtPath("/world/desk_mount/office_desk/desk")
    for mesh in desk.GetChildren():
        if not mesh.IsA(pxr.UsdGeom.Mesh):
            continue
        spec = layer.GetPrimAtPath(mesh.GetPath())
        sidecar = pxr.Usd.Stage.CreateInMemory()
        target = sidecar.DefinePrim("/Mesh", "Mesh")
        sidecar.SetDefaultPrim(target)
        for name in ("points", "faceVertexCounts", "faceVertexIndices", "primvars:st"):
            field = spec.attributes[name]
            pxr.Sdf.CopySpec(
                layer, field.path, sidecar.GetRootLayer(), target.GetPath().AppendProperty(name)
            )
            spec.RemoveProperty(field)
        path = layer_file(str(sidecar.GetRootLayer().ExportToString()), "mesh")
        mesh.GetReferences().AddReference(str(path))
    return UsdModel.from_layer(str(layer.ExportToString()), scene.source_path).with_hashes()


class G1DeskConfig(HardwareModuleConfig):
    usd: UsdModel = Field(default_factory=desk_model)


class G1Desk(HardwareModule):
    config: G1DeskConfig
    observations: In[WorldState]
    mounts = Mounts(PELVIS + "/imu_mount", TORSO + "/camera_mount", TORSO + "/lidar_mount")

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._entities = EntityIds()

    @cached_property
    def _joint_names(self) -> dict[str, str]:
        return {path: name for name, path in joint_paths(self.config.usd).items()}

    @cached_property
    def _static_edges(self) -> list[Transform]:
        # The authored poses of the pelvis and loose box are their initial poses only.
        return [t for t in super()._static_edges if t.child_frame_id not in (PELVIS, BOX)]

    @cached_property
    def _world_in_parent(self) -> dict[str, Transform]:
        """Physics poses are absolute. TF needs each free body relative to its USD parent."""
        static = {t.child_frame_id: t for t in self._static_edges}
        result = {}
        for parent, child in self.tf_edge_ids:
            if child in (PELVIS, BOX):
                pose = static[parent]
                while pose.frame_id != "world":
                    pose = static[pose.frame_id] + pose
                result[child] = pose.inverse()
        return result

    async def handle_observations(self, sample: WorldState) -> None:
        stamp = wall_time_ns(sample) / 1e9
        self._entities.learn(sample)
        paths = self._entities.by_id
        positions = {self._joint_names[paths[j.entity_id]]: j.position for j in sample.joints}
        edges = self.moving_transforms(positions, stamp)
        for body in sample.bodies:
            child = paths[body.entity_id]
            if child not in self._world_in_parent:
                continue
            p, q = body.pose.position, body.pose.orientation
            edge = self._world_in_parent[child] + Transform(
                translation=Vector3(p.x, p.y, p.z),
                rotation=Quaternion(q.x, q.y, q.z, q.w),
                child_frame_id=child,
            )
            edge.ts = stamp
            edges.append(edge)
        self.tfbuffer.publish(*edges)
