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

import pytest
import rerun as rr
import trimesh

pytest.importorskip("yourdfpy", reason="URDF visualization extra is not installed")

from dimos.visualization.rerun.urdf_robot import UrdfRobotStaticRerunFactory


def test_static_robot_logs_nothing_without_components(tmp_path: Path) -> None:
    trimesh.creation.box().export(tmp_path / "link.stl")
    urdf_path = tmp_path / "arm.urdf"
    urdf_path.write_text(
        '<robot name="arm"><link name="base"/><link name="mount"/>'
        '<link name="tip"><visual><geometry><mesh filename="link.stl"/></geometry></visual></link>'
        '<joint name="bracket" type="fixed"><parent link="base"/><child link="mount"/>'
        '<origin xyz="1 2 3" rpy="0 0 1.5707963267948966"/></joint>'
        '<joint name="hinge" type="continuous"><parent link="mount"/><child link="tip"/>'
        '<origin xyz="0 1 0"/><axis xyz="0 0 1"/></joint></robot>'
    )

    entities = UrdfRobotStaticRerunFactory(urdf_path=urdf_path, root_path="world/arm")(rr)

    assert {type(archetype) for _, archetype in entities} == {rr.Transform3D, rr.Mesh3D}
    # Rerun warns "Dropping chunk without components" for an archetype with no field set.
    assert all(archetype.as_component_batches() for _, archetype in entities)

    links = {path: item for path, item in entities if isinstance(item, rr.Transform3D)}
    mount = links["world/arm/base/mount"]
    assert mount.translation.as_arrow_array().to_pylist() == [[1, 2, 3]]
    # The first column is the rotated X axis.
    assert mount.mat3x3.as_arrow_array().to_pylist()[0][:3] == pytest.approx([0, 1, 0])
    assert "world/arm/base/mount/tip" not in links  # animated by JointState
