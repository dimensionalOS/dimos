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

from collections.abc import Iterable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
from unittest.mock import Mock

from pydantic import Field
import pytest
from pytest_mock import MockerFixture

# Before importing the sim, whose spawn points register a USD schema on import.
pytest.importorskip("pxr")

from dimos.robot.assets.model import UsdModel
from dimos.sim2 import scene
from dimos.sim2._sim2_test_helpers import start_scene
from dimos.sim2.modules.scene import SimScene, SimSceneConfig
from dimos.sim2.scene import (
    LOGISTICS,
    SpawnMounts,
    scene_usd,
)
from dimos.sim2.test_projection import acquisition
from dimos.utils.usd_utils import lfs
from dimos.utils.usd_utils.lfs import _is_lfs_pointer_file
from dimos.utils.usd_utils.pxr import load_pxr

pxr = load_pxr()


def _spot(name: str, translate: str, size: str = "1, 1, 2") -> str:
    return f"""
        def Xform "{name}" (prepend apiSchemas = ["DimosSpawnAPI"]) {{
            double3 xformOp:translate = ({translate})
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Cube "volume" {{
                uniform token purpose = "guide"
                double size = 1
                float3 xformOp:scale = ({size})
                uniform token[] xformOpOrder = ["xformOp:scale"]
            }}
        }}"""


def _room(spawns: str) -> str:
    return f"""#usda 1.0
(
    defaultPrim = "room"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "room" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{
    def Xform "desk" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Scope "aisle" {{{spawns}
    }}
}}
"""


def _scene(path: Path) -> type[SimScene]:
    class _RoomConfig(SimSceneConfig):
        usd: UsdModel = Field(default_factory=lambda: scene_usd(path))

    class _Room(SimScene):
        config: _RoomConfig
        mounts = SpawnMounts(path)

    return _Room


def test_a_scenes_spawn_points_are_its_mounts_and_its_only_published_frames(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "room.usda"
    path.write_text(_room(_spot("spot", "0, 3, 0") + _spot("shelf", "2, 0, 1", "0.3, 0.3, 0.3")))
    room = _scene(path)
    assert list(room.mounts) == ["room/aisle/shelf", "room/aisle/spot"]
    assert room.mounts.spot.frame == "room/aisle/spot"

    running = room()
    try:
        edges = "_usd_edges_as_namespaced_transforms"
        working_out = Mock(wraps=getattr(running, edges))
        monkeypatch.setattr(running, edges, working_out)
        stamps = [running.static_transforms(ts=float(tick)) for tick in range(3)]
    finally:
        running.stop()

    # Each spawn point is welded to the rigid body it is under, so that is its tf parent.
    assert {(t.frame_id, t.child_frame_id) for t in stamps[0]} == {
        ("room", "spot"),
        ("room", "shelf"),
    }
    spot = next(t for t in stamps[0] if t.child_frame_id == "spot")
    assert (spot.translation.x, spot.translation.y, spot.translation.z) == (0.0, 3.0, 0.0)
    # The edges are worked out once and only restamped after.
    assert working_out.call_count == 1
    assert [{t.ts for t in edges} for edges in stamps] == [{0.0}, {1.0}, {2.0}]


@pytest.mark.parametrize(
    "spawns, refusal",
    [
        ("", "needs spawn points"),
        ('def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {}', "has no volume"),
    ],
    ids=["no_spawn_points", "spawn_point_without_volume"],
)
def test_a_scene_with_unusable_spawn_points_is_refused(
    tmp_path: Path, spawns: str, refusal: str
) -> None:
    path = tmp_path / "room.usda"
    path.write_text(_room(spawns))
    with pytest.raises(ValueError, match=refusal):
        _scene(path)()


def test_threads_writing_the_same_layer_at_once_all_get_it() -> None:
    writers, turns = 8, 50
    start = threading.Barrier(writers)

    def write(turn: int) -> Path:
        start.wait()
        return scene.layer_file(f"#usda 1.0\n# {turn}\n", called="race")

    with ThreadPoolExecutor(writers) as pool:
        for turn in range(turns):
            layers = list(pool.map(write, [turn] * writers))
            assert len(set(layers)) == 1
            assert layers[0].read_text() == f"#usda 1.0\n# {turn}\n"


def test_a_mesh_the_layer_names_that_is_a_git_lfs_pointer_is_fetched_before_it_is_read(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    meshes = tmp_path / "robot" / "meshes"
    meshes.mkdir(parents=True)
    (meshes / "arm.usdc").write_text("version https://git-lfs.github.com/spec/v1\noid sha256:0\n")
    (meshes / "leg.usdc").write_bytes(b"PXR-USDC already fetched")
    robot = tmp_path / "robot" / "robot.usda"
    references = "".join(
        f'def Xform "{name}" (references = @./meshes/{name}.usdc@) {{}}\n'
        for name in ("arm", "leg")
    )
    robot.write_text(f"#usda 1.0\n{references}")
    pulled: list[list[Path]] = []

    def pull(paths: Iterable[Path]) -> None:
        pulled.append(sorted(path for path in paths if _is_lfs_pointer_file(path)))
        for path in pulled[-1]:
            path.write_bytes(b"PXR-USDC fetched")

    monkeypatch.setattr(lfs, "pull_lfs_files", pull)
    scene.usd_layer(UsdModel.from_file(robot))

    assert pulled == [[meshes / "arm.usdc"]]
    assert (meshes / "arm.usdc").read_bytes() == b"PXR-USDC fetched"


# Office 555's scene is LFS, over the hosted runner's pull cap.
def test_viewer_pose_samples_only_declared_scene_objects_and_repeats_still_ones(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, request: pytest.FixtureRequest
) -> None:
    path = tmp_path / "objects.usda"
    path.write_text(_room(_spot("spot", "0, 3, 0")))
    room = _scene(path)
    sim = room(object_pose_rate_hz=25)
    request.addfinalizer(sim.stop)
    observations, poses = start_scene(sim)
    bodies = {name: (0.2, 0.3, 0.4, 0, 0, 0.6, 0.8) for name in ("desk", "unknown", "main/desk")}
    observations.publish(acquisition(1.0, bodies))
    monkeypatch.setattr("dimos.utils.usd_utils.frames.open_stage", Mock(side_effect=AssertionError))
    # Samples between periods (40 ms at 25 Hz) are skipped; one crossing a boundary is not.
    for elapsed, count in ((1.01, 1), (1.04, 2)):
        observations.publish(acquisition(elapsed, bodies))
        assert len(poses.sent) == count
    (pose,) = poses.sent[-1].transforms
    assert (pose.frame_id, pose.child_frame_id) == ("room", "room/desk")
    assert pose.ts == 1.04
    assert pose.translation.x == 0.2 and pose.rotation.z == 0.6 and pose.rotation.w == 0.8
    # A body the layout marks as a robot is no scene object, so a due sample with only it publishes nothing.
    observations.publish(acquisition(1.08, bodies, robots=("desk",)))
    assert len(poses.sent) == 2


def test_a_failed_scene_install_leaves_no_partial_file(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    mocker.patch.object(Path, "replace", side_effect=OSError("full disk"))
    with pytest.raises(OSError, match="full disk"):
        scene._write_whole(tmp_path / "layer.usda", b"layer")
    assert not list(tmp_path.iterdir())


def test_the_logistics_sun_shines_straight_down() -> None:
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(LOGISTICS))
    (sun,) = [prim for prim in stage.Traverse() if prim.GetTypeName() == "DistantLight"]
    to_world = pxr.UsdGeom.Xformable(sun).ComputeLocalToWorldTransform(pxr.Usd.TimeCode.Default())
    # A DistantLight shines down its own -Z.
    shines = to_world.TransformDir(pxr.Gf.Vec3d(0, 0, -1)).GetNormalized()
    assert tuple(shines) == pytest.approx((0, 0, -1))
