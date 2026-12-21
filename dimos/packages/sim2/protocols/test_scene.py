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

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
from typing import Any
from unittest.mock import Mock

import pytest

# Before importing the sim, whose spawn points register a USD schema on import.
pytest.importorskip("pxr")

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from dimos.packages.sim2.protocols import scene
from dimos.packages.sim2.protocols.environments import LOGISTICS, OFFICE_555
from dimos.packages.sim2.protocols.scene import (
    Environment,
    SpawnMounts,
    overlay_usds,
    scene_spawn_points,
    scene_usd,
    spawn_frames_in_file,
    spawn_volume_paths,
)
from dimos.packages.sim2.protocols.sim import SimWorld, compose_usds
from dimos.packages.sim2.tests.toy import TOY
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace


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


def _world(path: Path) -> SimWorld:
    """A world on the scene file at ``path``: the hardware its spawn points are the mounts of."""
    return SimWorld(env=Environment(path))


def test_a_scenes_spawn_points_are_its_mounts_and_its_only_published_frames(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / "room.usda"
    path.write_text(_room(_spot("spot", "0, 3, 0") + _spot("shelf", "2, 0, 1", "0.3, 0.3, 0.3")))
    env = Environment(path)
    assert list(env.mounts) == ["room/aisle/shelf", "room/aisle/spot"]
    assert env.mounts.spot.frame == "room/aisle/spot"

    running = _world(path)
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


def test_a_declared_spawn_point_is_a_mount_before_the_file_is_read(tmp_path: Path) -> None:
    path = tmp_path / "room.usda"
    mounts = SpawnMounts(path, "room/aisle/spot", "room/aisle/gone")
    # No file yet: a declared spawn point is a mount without reading it.
    assert mounts.spot.frame == "room/aisle/spot"
    path.write_text(_room(_spot("spot", "0, 3, 0")))
    # Reading it refuses a declared frame that is not one of its spawn points.
    with pytest.raises(ValueError, match="room/aisle/gone"):
        list(mounts)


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
        _world(path)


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


_TOY = """#usda 1.0
(defaultPrim = "{name}")
def Xform "{name}" {{
    def Xform "base_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{
        def Cube "box" {{
            double3 xformOp:scale = (0.4, 0.3, 0.1)
            uniform token[] xformOpOrder = ["xformOp:scale"]
        }}
        def Xform "mount" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {{
            double3 xformOp:translate = (0.1, 0, 0.1)
            float3 xformOp:rotateXYZ = (0, 0, 17.188734)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
        }}
    }}
    def PhysicsFixedJoint "base_to_mount" {{
        rel physics:body0 = </{name}/base_link>
        rel physics:body1 = </{name}/base_link/mount>
        point3f physics:localPos0 = (0.1, 0, 0.1)
        quatf physics:localRot0 = (0.98877108, 0, 0, 0.14943813)
    }}
}}
"""

# The toy's frame an arm mounts on in these tests, and so the arm's namespace.
_MOUNT = "toy/base_link/mount"


def _stage(usd: str) -> Any:
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    return Usd.Stage.Open(layer)


def _toy_usd(name: str = "toy", physics_scene: bool = False) -> str:
    """The toy as USD, under another robot name so its top prim is another prim."""
    toy = _TOY.format(name=name)
    return toy + 'def PhysicsScene "PhysicsScene" {}\n' if physics_scene else toy


def _welds(stage: Any) -> list[Any]:
    return [prim for prim in stage.Traverse() if prim.GetName() == "weld"]


def test_a_mounted_part_overlays_under_its_mount_welded_where_it_stands() -> None:
    root = _toy_usd(physics_scene=True)
    arm = usd_under_namespace(_toy_usd("arm_sub", physics_scene=True), _MOUNT)
    composed = overlay_usds(root, [(arm, _MOUNT)])
    stage = _stage(composed)

    assert stage.GetPrimAtPath(f"/{_MOUNT}/arm_sub/base_link")
    assert stage.GetDefaultPrim().GetName() == "toy"
    # Its joints still point at its own links.
    joint = stage.GetPrimAtPath(f"/{_MOUNT}/arm_sub/base_to_mount")
    assert str(joint.GetRelationship("physics:body0").GetTargets()[0]) == (
        f"/{_MOUNT}/arm_sub/base_link"
    )
    (weld,) = _welds(stage)
    assert weld.IsA(UsdPhysics.FixedJoint)
    assert str(weld.GetRelationship("physics:body0").GetTargets()[0]) == f"/{_MOUNT}"
    assert str(weld.GetRelationship("physics:body1").GetTargets()[0]) == (
        f"/{_MOUNT}/arm_sub/base_link"
    )
    for side in ("0", "1"):
        assert weld.GetAttribute(f"physics:localPos{side}").Get() == Gf.Vec3f(0.0, 0.0, 0.0)
        assert weld.GetAttribute(f"physics:localRot{side}").Get() == Gf.Quatf(1.0, 0.0, 0.0, 0.0)
    # Only the root's physics scene survives.
    scenes = [str(prim.GetPath()) for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    assert scenes == ["/PhysicsScene"]
    assert usd_frame_names(composed) == usd_frame_names(root) | usd_frame_names(arm)

    # A part on a plain prim (a site) is welded to the body above it, where the prim puts it.
    spot = "toy/base_link/spot"
    sited = _toy_usd().replace(
        'def Cube "box" {',
        'def Xform "spot" {\ndouble3 xformOp:translate = (1, 2, 0)\n'
        'uniform token[] xformOpOrder = ["xformOp:translate"]\n}\ndef Cube "box" {',
    )
    arm = usd_under_namespace(_toy_usd("arm_sub"), spot)
    stage = _stage(overlay_usds(sited, [(arm, spot)]))
    (weld,) = _welds(stage)
    assert str(weld.GetRelationship("physics:body0").GetTargets()[0]) == "/toy/base_link"
    assert weld.GetAttribute("physics:localPos0").Get() == Gf.Vec3f(1.0, 2.0, 0.0)

    marker = '#usda 1.0\n(defaultPrim = "marker")\ndef Xform "marker" {}\n'
    stage = _stage(overlay_usds(_toy_usd(), [(usd_under_namespace(marker, _MOUNT), _MOUNT)]))
    assert stage.GetPrimAtPath(f"/{_MOUNT}/marker")
    assert not _welds(stage)


_SCENE = """#usda 1.0
(defaultPrim = "room")
def Xform "room" {}
def Material "Materials" {
    def Material "paint" {
        custom string dimos_owner = "room"
    }
}
"""

_PAINTED_ARM = """#usda 1.0
(defaultPrim = "arm")
def Xform "arm" {
    def Mesh "shell" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        rel material:binding = </Materials/paint>
        rel material:binding:physics = </Materials/rubber>
    }
    def Mesh "coat" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        rel material:binding = </Materials/paint>
        rel material:binding:physics = </Materials/paint>
    }
    def Mesh "shadowed" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        rel material:binding = </Looks/paint>
        rel material:binding:physics = </paint>
    }
    def Xform "looks" (prepend apiSchemas = ["MaterialBindingAPI", "CollectionAPI:trim"]) {
        prepend rel collection:trim:includes = </Parts/trim>
        rel material:binding:collection:trim = [<.collection:trim>, </Materials/chrome>]
    }
}
def Scope "Materials" {
    def Material "paint" {
        custom string dimos_owner = "arm"
    }
    def Material "rubber" {}
    def Material "chrome" {}
}
def Xform "Parts" {
    def Xform "trim" {}
}
def Scope "Looks" {
    def Material "paint" {
        custom string dimos_owner = "looks"
    }
}
def Material "paint" {
    custom string dimos_owner = "root"
}
"""


def _mounted_in_the_room(usd: str) -> Any:
    return _stage(overlay_usds(_SCENE, [(usd_under_namespace(usd, "room"), "room")]))


def _targets(stage: Any, prim_path: str, relationship: str) -> list[Any]:
    return list(stage.GetPrimAtPath(prim_path).GetRelationship(relationship).GetTargets())


def _owner(stage: Any, path: Any) -> str:
    return stage.GetPrimAtPath(path).GetAttribute("dimos_owner").Get()


def test_a_mounted_part_keeps_every_material_and_member_it_binds_beside_its_default_prim() -> None:
    stage = _mounted_in_the_room(_PAINTED_ARM)

    (paint,) = _targets(stage, "/room/arm/shell", "material:binding")
    assert str(paint) != "/Materials/paint", "the arm is wearing the room's paint"
    assert _owner(stage, paint) == "arm"
    assert _owner(stage, "/Materials/paint") == "room"
    (rubber,) = _targets(stage, "/room/arm/shell", "material:binding:physics")
    assert stage.GetPrimAtPath(rubber), f"the physics material at {rubber} was left behind"
    collection, chrome = _targets(stage, "/room/arm/looks", "material:binding:collection:trim")
    assert str(collection) == "/room/arm/looks.collection:trim"
    assert stage.GetPrimAtPath(chrome), f"the chrome material at {chrome} was left behind"
    (trim,) = _targets(stage, "/room/arm/looks", "collection:trim:includes")
    assert stage.GetPrimAtPath(trim), f"the collection member at {trim} was left behind"
    # Two bindings to one material stay one, and /Looks/paint and /paint never land on each other.
    for mesh, owners in (("coat", ["arm", "arm"]), ("shadowed", ["looks", "root"])):
        bound = [
            target
            for relationship in ("material:binding", "material:binding:physics")
            for target in _targets(stage, f"/room/arm/{mesh}", relationship)
        ]
        assert [_owner(stage, path) for path in bound] == owners
        assert (bound[0] == bound[1]) == (mesh == "coat")


_SPOT = "logistics/spawns/go2"


@pytest.mark.parametrize(
    "volume_scale, toy_at, refusal",
    [
        ("1.2, 1.2, 1", "(0, 0, 0)", None),
        # The toy's own USD puts its base 9 m off its mount, outside the spot.
        ("1.2, 1.2, 1", "(9, 9, 9)", "too big for the spawn points"),
        ("0.05, 0.05, 0.05", "(0, 0, 0)", rf"(?s)too big for the spawn points.*{_SPOT}"),
    ],
    ids=["fits", "measured_where_it_stands", "too_big"],
)
def test_a_robot_is_placed_only_where_it_fits_its_spawn_point(
    tmp_path: Path, volume_scale: str, toy_at: str, refusal: str | None
) -> None:
    logistics = tmp_path / "logistics.usda"
    logistics.write_text(
        LOGISTICS.path.read_text().replace(
            "float3 xformOp:scale = (1.2, 1.2, 1)", f"float3 xformOp:scale = ({volume_scale})"
        )
    )
    assert spawn_volume_paths(logistics) == {f"/{_SPOT}/volume"}
    toy = usd_under_namespace(UsdModel.from_file(TOY).usd.replace("(9, 9, 9)", toy_at), _SPOT)
    usds = [(scene_usd(logistics).usd, None), (toy, _SPOT)]
    if refusal is None:
        assert f"{_SPOT}/{UsdModel.from_file(TOY).root_link}" in compose_usds(usds).frame_names()
    else:
        with pytest.raises(ValueError, match=refusal):
            compose_usds(usds)


# Office 555's scene is LFS, over the hosted runner's pull cap.
@pytest.mark.self_hosted
def test_office_555_has_spawn_points_on_both_floors_and_for_objects() -> None:
    names = {frame.rpartition("/")[2] for frame in spawn_frames_in_file(OFFICE_555.path)}
    assert {"main", "left", "right", "overview"} <= names
    assert len([n for n in names if n.startswith("ground_") and "_on_" not in n]) >= 15
    assert len([n for n in names if n.startswith("upper_") and "_on_" not in n]) >= 10
    assert len([n for n in names if "_on_" in n]) >= 10

    stage = Usd.Stage.Open(str(OFFICE_555.path))
    cache = UsdGeom.XformCache()
    floors = {
        round(
            cache.GetLocalToWorldTransform(
                stage.GetPrimAtPath(f"/{point.frame}")
            ).ExtractTranslation()[2],
            1,
        )
        for point in scene_spawn_points(OFFICE_555.path.read_text(), OFFICE_555.path.parent)
        if point.name.startswith(("ground_", "upper_")) and "_on_" not in point.name
    }
    assert floors == {0.0, 4.7}


def test_a_scene_made_only_of_sublayers_has_the_spawn_points_they_hold(tmp_path: Path) -> None:
    """A live scene's root only sublayers one layer per concern (recording2sim's sim_live): its spawn points, and
    their volumes, are found in those sublayers without composing anything."""
    (tmp_path / "spawns.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "street"\n)\n\nover "street"\n{\n    over "spawns"\n    {\n'
        '        def Xform "robot" (\n            prepend apiSchemas = ["DimosSpawnAPI"]\n        )\n        {\n'
        '            def Cube "volume"\n            {\n                uniform token purpose = "guide"\n            }\n        }\n    }\n}\n'
    )
    (tmp_path / "base.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "street"\n)\n\ndef Xform "street"\n{\n    def Scope "spawns"\n    {\n    }\n}\n'
    )
    (tmp_path / "scene.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "street"\n    subLayers = [\n        @spawns.usda@,\n        @base.usda@\n    ]\n)\n'
    )
    assert spawn_frames_in_file(tmp_path / "scene.usda") == ["street/spawns/robot"]
    assert spawn_volume_paths(tmp_path / "scene.usda") == {"/street/spawns/robot/volume"}


def test_a_scene_made_of_sublayers_keeps_them_under_its_mounted_parts(tmp_path: Path) -> None:
    """A root layer that is only sublayers (the live recording2sim scene) composes with its sublayers' prims, the parts beside them."""
    ground = tmp_path / "ground.usda"
    ground.write_text('#usda 1.0\nover "toy" {\n    def Cube "ground" {}\n}\n')
    root = _toy_usd().replace(
        '(defaultPrim = "toy")', f'(defaultPrim = "toy"\n    subLayers = [@{ground}@]\n)', 1
    )
    arm = usd_under_namespace(_toy_usd("arm_sub"), _MOUNT)
    stage = _stage(overlay_usds(root, [(arm, _MOUNT)]))

    assert stage.GetPrimAtPath("/toy/ground")
    assert stage.GetPrimAtPath(f"/{_MOUNT}/arm_sub/base_link")
