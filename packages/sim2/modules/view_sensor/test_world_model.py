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

from collections import Counter
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest

# Every scene here is a USD layer, which MuJoCo reads only with mujoco-usd (none on Python 3.10 or linux-aarch64).
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.robot.assets.model import UsdModel
from packages.sim2.modules.view_sensor import world_model as world_models
from packages.sim2.protocols.sim import SimulatedRobot, WorldMirror
from packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
from packages.sim2_mujoco.modules.mujoco.test_backend import (
    PACING,
    SCENE,
    TOY,
    _composed,
    _scene,
    _spot,
)

# The scene's one jointless body, which fusing folds into the world body.
SHELF = "/scene/Geometry/shelf"


@pytest.fixture
def toy() -> UsdModel:
    return UsdModel.from_file(TOY)


def _backend(world: UsdModel, robots: list[SimulatedRobot], fuse: bool) -> MujocoBackend:
    return MujocoBackend(world, robots, **PACING, fuse_static=fuse, cache_world=False)


def _bytes(model: mujoco.MjModel) -> bytes:
    buffer = np.zeros(mujoco.mj_sizeModel(model), np.uint8)
    mujoco.mj_saveModel(model, None, buffer)
    return buffer.tobytes()


def _looks(model: mujoco.MjModel) -> Counter[tuple[Any, ...]]:
    """Each geom's name, group, collision bits and material, as cameras and contacts see it."""
    return Counter(
        (
            model.geom(geom).name,
            int(model.geom_group[geom]),
            int(model.geom_contype[geom]),
            int(model.geom_conaffinity[geom]),
            int(model.geom_matid[geom]),
        )
        for geom in range(model.ngeom)
    )


def test_fusing_folds_only_static_scene_bodies_and_keeps_what_the_world_reports(
    toy: UsdModel,
) -> None:
    world = _composed(
        _scene(free=_spot(-1.0, 0.0, 1.0), mounted=_spot(1.0, 0.0, 1.0)),
        {"free": toy, "mounted": toy},
    )
    robots = [SimulatedRobot("free", toy), SimulatedRobot("mounted", toy, free=False)]
    plain, fused = _backend(world, robots, fuse=False), _backend(world, robots, fuse=True)
    bodies = {fused.model.body(body).name for body in range(fused.model.nbody)}
    assert SHELF not in bodies and fused.model.nbody == plain.model.nbody - 1
    # A mounted robot's jointless base and the moving crate stay bodies of their own.
    assert {"free/base", "mounted/base", "/scene/Geometry/crate"} <= bodies
    assert fused.model.nsensor == plain.model.nsensor == 0, "the marks that kept bodies whole stay"
    assert _looks(fused.model) == _looks(plain.model)
    assert fused._roots.keys() == plain._roots.keys()
    assert fused._joints == plain._joints
    reported = []
    for backend in (plain, fused):
        mirror = WorldMirror()
        mirror.apply(backend.frame())
        reported.append(sorted(mirror.ids))
    assert reported[0] == reported[1]


def test_fusing_keeps_the_hardware_mounted_on_a_robot(toy: UsdModel) -> None:
    """Two lidars' bodies under a robot (named by prim path, as their names alone would clash) stay, so their frames do: a native sensor finds them in the world's shapes."""
    from dimos.utils.usd_utils.layers import usd_under_namespace
    from packages.sim2.protocols.sim import compose_usds

    mid360 = UsdModel.from_file(
        Path(world_models.__file__).parents[1] / "livox" / "assets" / "mid360.usda"
    )
    mounts = [f"scene/free/toy/Geometry/base/{frame}" for frame in ("head/lidar", "l1_up")]
    world = compose_usds(
        [
            (_scene(free=_spot(0.0, 0.0, 1.0)).usd, None),
            (usd_under_namespace(toy.usd, "scene/free"), "scene/free"),
            *[(usd_under_namespace(mid360.usd, mount), mount) for mount in mounts],
        ]
    )
    fused = _backend(world, [SimulatedRobot("free", toy)], fuse=True).model
    bodies = [fused.body(body).name for body in range(fused.nbody)]
    for mount in mounts:
        assert [body for body in bodies if body.endswith(f"{mount}/mid360/lidar_link")], bodies


def test_robots_still_land_on_a_fused_shelf_and_the_floor(toy: UsdModel) -> None:
    # The shelf's top is at z 1.02; one robot drops onto it, the other onto the floor.
    world = _composed(
        _scene(over=_spot(2.0, 0.0, 3.0), beside=_spot(-2.0, 0.0, 1.0)),
        {"over": toy, "beside": toy},
    )
    backend = _backend(world, [SimulatedRobot("over", toy), SimulatedRobot("beside", toy)], True)
    model, data = backend.model, backend.data
    for _ in range(round(3.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    assert 1.02 < data.body("over/base").xpos[2] < 1.5, "the robot fell through the fused shelf"
    assert 0.0 < data.body("beside/base").xpos[2] < 0.5, "the robot fell through the floor"


def test_a_cached_world_is_the_one_built_and_any_changed_layer_byte_rebuilds_it(
    toy: UsdModel, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(world_models, "CACHE", tmp_path / "cache")
    built = []
    build = world_models._build
    monkeypatch.setattr(world_models, "_build", lambda *args: built.append(args) or build(*args))
    # The scene is a sublayer of the root layer, so a byte of a layer the root only names counts.
    part = tmp_path / "part.usda"
    part.write_text(SCENE.read_text())
    root = tmp_path / "root.usda"
    root.write_text(f'#usda 1.0\n(\n    defaultPrim = "scene"\n    subLayers = [@{part}@]\n)\n')

    def world() -> mujoco.MjModel:
        model, _shapes, _temporary = world_models.world_model(
            root, [], fuse_static=True, cache=True
        )
        return model

    first = world()
    assert len(built) == 1 and len(list((tmp_path / "cache").glob("*.mjb"))) == 1
    again = world()
    assert len(built) == 1, "an unchanged world was built again"
    assert _bytes(again) == _bytes(first)

    # The shelf moves a meter, in the sublayer.
    part.write_text(SCENE.read_text().replace("(2, 0, 1)", "(3, 0, 1)", 1))
    moved = world()
    assert len(built) == 2
    shelf = mujoco.mj_name2id(moved, mujoco.mjtObj.mjOBJ_GEOM, f"{SHELF}/shelf_box")
    assert moved.geom_pos[shelf][0] == pytest.approx(3.0)
    cached = list((tmp_path / "cache").glob("*.mjb"))
    assert len(cached) == 1, f"the stale world was kept: {cached}"

    # A look-only layer stacked over it (a colour) changes bytes but not the world: read from the cache.
    look = tmp_path / "look.usda"
    look.write_text('#usda 1.0\nover "scene"\n{\n    custom float dimos:look:exposure = 0.5\n}\n')
    root.write_text(
        f'#usda 1.0\n(\n    defaultPrim = "scene"\n    subLayers = [@{look}@, @{part}@]\n)\n'
    )
    world()
    built_with_look = len(built)
    look.write_text(look.read_text().replace("0.5", "0.7"))
    world()
    assert len(built) == built_with_look, "a look-only edit rebuilt the world"


@pytest.mark.parametrize("moving", [False, True])
def test_a_flat_look_mesh_on_a_static_or_moving_body_compiles(moving: bool) -> None:
    """A tree card (a flat quad, a look only) on a static object's body, and a flag on a free body: MuJoCo refused to compile such a
    mesh ("mesh volume is too small"), and with it the whole world; the free body keeps its own mass."""

    def spec() -> mujoco.MjSpec:
        world = mujoco.MjSpec()
        world.compiler.discardvisual = True
        card = world.add_mesh()
        card.name = "card"
        card.uservert = [-1, 0, 0, 1, 0, 0, 1, 0, 3, -1, 0, 3]
        card.userface = [0, 1, 2, 0, 2, 3]
        body = (
            world.worldbody.add_body()
        )  # a placed object's own body, with no joint unless it moves
        if moving:
            body.add_freejoint()
            box = body.add_geom()
            box.type, box.size, box.mass = mujoco.mjtGeom.mjGEOM_BOX, [0.2, 0.2, 0.2], 2.0
        look = body.add_geom()
        look.type, look.meshname, look.contype, look.conaffinity = (
            mujoco.mjtGeom.mjGEOM_MESH,
            "card",
            0,
            0,
        )
        return world

    with pytest.raises(ValueError, match="mesh volume is too small"):
        spec().compile()
    world = spec()
    world_models.shell_visual_meshes(world)
    model = world.compile()
    if moving:
        assert model.body_mass[1] == pytest.approx(2.0)


def test_a_scene_exported_unchanged_to_another_folder_keys_the_same_world(tmp_path: Path) -> None:
    for folder in ("v1", "v2"):
        d = tmp_path / folder
        d.mkdir()
        (d / "part.usda").write_text('#usda 1.0\n(defaultPrim = "part")\ndef Xform "part"\n{\n}\n')
        (d / "scene.usda").write_text(
            f'#usda 1.0\n(defaultPrim = "w")\ndef Xform "w"\n{{\n    def "p" (\n        prepend references = @{d / "part.usda"}@\n    )\n    {{\n    }}\n}}\n'
        )
    a = world_models._cache_key(tmp_path / "v1" / "scene.usda", [], True)
    b = world_models._cache_key(tmp_path / "v2" / "scene.usda", [], True)
    assert a is not None and a == b
    (tmp_path / "v2" / "part.usda").write_text(
        '#usda 1.0\n(defaultPrim = "part")\ndef Xform "part"\n{\n    def Xform "x"\n    {\n    }\n}\n'
    )
    assert world_models._cache_key(tmp_path / "v2" / "scene.usda", [], True) != a


def test_changing_any_sublayer_changes_the_world_key(tmp_path: Path) -> None:
    layer = '#usda 1.0\ndef Xform "{name}"\n{{\n}}\n'
    (tmp_path / "scene.usda").write_text(
        '#usda 1.0\n(\n    defaultPrim = "w"\n    subLayers = [@street.usda@, @dock.usda@]\n)\ndef Xform "w"\n{\n}\n'
    )
    (tmp_path / "dock.usda").write_text("#usda 1.0\n(\n    subLayers = [@dock_props.usda@]\n)\n")
    for name in ("street", "dock_props"):
        (tmp_path / f"{name}.usda").write_text(layer.format(name=name))
    keys = [world_models._cache_key(tmp_path / "scene.usda", [], True)]
    # a direct sublayer, then one stacked below another
    for name in ("street", "dock_props"):
        (tmp_path / f"{name}.usda").write_text(layer.format(name=name + "_moved"))
        keys.append(world_models._cache_key(tmp_path / "scene.usda", [], True))
    assert None not in keys and len(set(keys)) == len(keys)


def test_editing_only_a_texture_keeps_the_world_key(tmp_path: Path) -> None:
    (tmp_path / "wood.png").write_bytes(b"one")
    (tmp_path / "scene.usda").write_text(
        '#usda 1.0\n(defaultPrim = "w")\ndef Xform "w"\n{\n    def Shader "s"\n    {\n        uniform token info:id = "UsdUVTexture"\n        asset inputs:file = @wood.png@\n    }\n}\n'
    )
    before = world_models._cache_key(tmp_path / "scene.usda", [], True)
    (tmp_path / "wood.png").write_bytes(b"two")
    assert (
        before is not None and world_models._cache_key(tmp_path / "scene.usda", [], True) == before
    )
    (tmp_path / "scene.usda").write_text(
        (tmp_path / "scene.usda").read_text().replace('"s"', '"t"')
    )
    assert world_models._cache_key(tmp_path / "scene.usda", [], True) != before


LOOK = """#usda 1.0
over "w"
{{
    def Material "m"
    {{
        token outputs:surface.connect = </w/m/s.outputs:surface>
        def Shader "s"
        {{
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = ({color})
            float inputs:opacity = {opacity}
            token outputs:surface
        }}
    }}
    over "box"
    {{
        color3f[] primvars:displayColor = [({color})]
        token visibility = "{visibility}"
    }}
}}
"""
GEO = """#usda 1.0
def Xform "w"
{{
    def Cube "box"
    {{
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
"""


@pytest.mark.parametrize(
    "edit, rebuilds",
    [
        ({"color": "0.2, 0.3, 0.4"}, False),
        ({"opacity": "0.5"}, True),
        ({"visibility": "invisible"}, True),
        ({"x": "1"}, True),
    ],
)
def test_only_a_look_edit_keeps_the_world_key(
    tmp_path: Path, edit: dict[str, str], rebuilds: bool
) -> None:
    def write(
        color: str = "1, 1, 1", opacity: str = "1", visibility: str = "inherited", x: str = "0"
    ) -> Any:
        (tmp_path / "look.usda").write_text(
            LOOK.format(color=color, opacity=opacity, visibility=visibility)
        )
        (tmp_path / "geo.usda").write_text(GEO.format(x=x))
        (tmp_path / "scene.usda").write_text(
            '#usda 1.0\n(\n    defaultPrim = "w"\n    subLayers = [@look.usda@, @geo.usda@]\n)\n'
        )
        return world_models._cache_key(tmp_path / "scene.usda", [], True)

    before = write()
    after = write(**edit)
    assert before is not None and (after != before) == rebuilds


def test_a_look_edit_fetched_into_a_new_hardware_folder_keeps_the_world_key(tmp_path: Path) -> None:
    # A fetched hardware's files land in a folder named by their content, so a look edit moves every file; a layer outside it (the live scene) puts the folder inside every relative path.
    shared = tmp_path / "shared.usda"
    shared.write_text('#usda 1.0\ndef Xform "w"\n{\n}\n')

    def fetched(folder: str, exposure: str) -> Path:
        files = tmp_path / "hardware_files" / folder / "files"
        files.mkdir(parents=True)
        (files / "geo.usda").write_text(GEO.format(x="0"))
        (files / "scene.usda").write_text(
            f'#usda 1.0\n(\n    defaultPrim = "w"\n    subLayers = [@{files / "geo.usda"}@, @{shared}@]\n)\n'
            f'over "w"\n{{\n    custom float dimos:look:exposure = {exposure}\n}}\n'
        )
        return files / "scene.usda"

    before = world_models._cache_key(fetched("aaaa", "-0.2"), [], True)
    after = world_models._cache_key(fetched("bbbb", "-0.19"), [], True)
    assert before is not None and before == after
