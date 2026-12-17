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

# Every body here is read out of a USD layer, and a runner without usd-core cannot read one.
pytest.importorskip("pxr")

from dimos.packages.sim2.protocols.scene import scene_usd
from dimos.packages.sim2.protocols.scenes import DIMSIM_ROOM, DimSimRoom
from dimos.packages.sim2.protocols.sim import compose_usds
from dimos.packages.sim2_dimsim.modules.dimsim.scene import stage_bodies
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.layers import usd_under_namespace

BOT = "dimsim_room/spawns/go2"
BOT_USD = Path(__file__).parent / "assets" / "planar_bot.usda"


def _bodies(usd: UsdModel, exclude: tuple[str, ...] = ()) -> dict[str, dict]:
    from dimos.utils.usd_utils.pxr import layer_from, load_pxr

    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "a scene", usd.asset_root))
    return {body["name"]: body for body in stage_bodies(pxr, stage, exclude)[0]}


def test_the_room_is_a_scene_of_fixed_pieces_and_a_crate_with_one_spawn_point() -> None:
    assert list(DimSimRoom.mounts) == [BOT]
    bodies = _bodies(scene_usd(DIMSIM_ROOM))
    fixed = {name for name, body in bodies.items() if "mass" not in body}
    assert fixed == {
        f"/dimsim_room/Geometry/{piece}"
        for piece in ("floor", "north_wall", "south_wall", "east_wall", "west_wall", "table")
    }
    wall = bodies["/dimsim_room/Geometry/north_wall"]
    assert wall["pos"] == pytest.approx([0.0, 3.05, 0.6])
    assert wall["geoms"][0]["type"] == "box"
    assert wall["geoms"][0]["size"] == pytest.approx([3.1, 0.05, 0.6])
    # The crate is dynamic and addressable by a short name, and no spawn volume is a body.
    crate = bodies["crate"]
    assert crate["mass"] == 2.0
    assert crate["pos"] == pytest.approx([1.5, 0.0, 0.2])
    assert crate["geoms"][0]["size"] == pytest.approx([0.2, 0.2, 0.2])
    assert len(bodies) == 7


def test_a_robot_in_a_composed_room_is_left_out_of_it() -> None:
    bot = UsdModel.from_file(BOT_USD)
    room = resolve_usd_assets(scene_usd(DIMSIM_ROOM).usd, str(DIMSIM_ROOM.parent))
    composed = compose_usds([(room, None), (usd_under_namespace(bot.usd, BOT), BOT)])
    # Mounted in, its joints are there: only a robot the world moves itself may have them.
    with pytest.raises(ValueError, match="no joint between bodies"):
        _bodies(composed)
    left = _bodies(composed, exclude=(BOT,)).values()
    assert not [geom for body in left for geom in body["geoms"] if f"/{BOT}/" in geom["name"]]


def test_a_body_fixed_to_the_world_stays_fixed_and_a_joint_between_bodies_is_refused() -> None:
    fixed = UsdModel.from_file(
        Path(__file__).parents[3] / "sim2" / "modules" / "view_sensor" / "assets" / "scene.usda"
    )
    shelf = _bodies(fixed)["/scene/Geometry/shelf"]
    assert "mass" not in shelf, "the shelf would fall, its joint dropped"
    hinged = fixed.usd.replace("PhysicsFixedJoint", "PhysicsRevoluteJoint")
    with pytest.raises(ValueError, match="no joint between bodies"):
        _bodies(UsdModel.from_layer(hinged))


def test_a_body_with_no_mass_weighs_its_volume_at_its_density_or_water_s() -> None:
    def cube(density: str) -> str:
        return (
            '#usda 1.0\n(\n    defaultPrim = "scene"\n    metersPerUnit = 1\n)\ndef Xform "scene" {\n'
            '    def Cube "box" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {\n'
            f"        double size = 0.5\n{density}    }}\n}}\n"
        )

    assert _bodies(UsdModel.from_layer(cube("")))["box"]["mass"] == pytest.approx(125.0)
    dense = cube("        float physics:density = 2000\n")
    assert _bodies(UsdModel.from_layer(dense))["box"]["mass"] == pytest.approx(250.0)
