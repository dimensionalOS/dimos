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
from unittest.mock import Mock

from pydantic import Field
import pytest

pytest.importorskip("pxr")

from dimos.core.coordination.module_coordinator import _connect_module_refs
from dimos.robot.assets.model import UsdModel
from dimos.sim2._sim2_test_helpers import start_scene
from dimos.sim2.modules.scene import Logistics, SimScene, SimSceneConfig
from dimos.sim2.scene import SpawnMounts, scene_usd
from dimos.sim2.test_projection import acquisition

# The room's root sits 5 m along x, turned 90 degrees about z.
_MOVED_ROOM = """#usda 1.0
(
    defaultPrim = "room"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "room" {
    double3 xformOp:translate = (5, 0, 0)
    float xformOp:rotateZ = 90
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ"]
    def Xform "desk" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {
        def Cube "volume" {
            uniform token purpose = "guide"
            double size = 1
        }
    }
}
"""


def test_a_scene_without_viewer_poses_builds_without_a_simulated_world() -> None:
    _connect_module_refs(Logistics.blueprint(), Mock())


@pytest.fixture
def moved_room(tmp_path: Path) -> type[SimScene]:
    path = tmp_path / "moved.usda"
    path.write_text(_MOVED_ROOM)

    class _RoomConfig(SimSceneConfig):
        usd: UsdModel = Field(default_factory=lambda: scene_usd(path))

    class _Room(SimScene):
        config: _RoomConfig
        mounts = SpawnMounts(path)

    return _Room


@pytest.mark.parametrize("name", ["desk", "room/desk"])
def test_scene_object_poses_are_relative_to_a_moved_scene_root(
    moved_room: type[SimScene], request: pytest.FixtureRequest, name: str
) -> None:
    room = moved_room(object_pose_rate_hz=25)
    request.addfinalizer(room.stop)
    observations, poses = start_scene(room)
    # Physics reports the desk where the USD puts it in the world: 1 m along the root's turned x.
    desk = (5, 1, 0, 0, 0, 0.70710678, 0.70710678)
    # Without a layout, the entity is the body's full path.
    observations.publish(acquisition(1.0, {name: desk}, layout="/" not in name))
    (published,) = poses.sent
    (pose,) = published.transforms
    assert (pose.frame_id, pose.child_frame_id) == ("room", "room/desk")
    assert pose.translation.x == pytest.approx(1) and pose.translation.y == pytest.approx(0)
    assert pose.rotation.w == pytest.approx(1) and pose.ts == pytest.approx(1)
    # The next sample inside the rate's period is not published again.
    observations.publish(acquisition(1.01, {name: desk}, layout="/" not in name))
    assert len(poses.sent) == 1


def test_scene_object_poses_leave_out_robots(
    moved_room: type[SimScene], request: pytest.FixtureRequest
) -> None:
    room = moved_room(object_pose_rate_hz=25)
    request.addfinalizer(room.stop)
    observations, poses = start_scene(room)
    observations.publish(acquisition(1.0, {"desk": (5, 1, 0, 0, 0, 0, 1)}, robots=["desk"]))
    assert poses.sent == []


def test_a_scene_reading_the_world_needs_a_simulated_world(
    moved_room: type[SimScene], request: pytest.FixtureRequest
) -> None:
    room = moved_room(object_pose_rate_hz=25)
    request.addfinalizer(room.stop)
    with pytest.raises(ValueError, match="needs a simulated world"):
        room.mirror_world()
