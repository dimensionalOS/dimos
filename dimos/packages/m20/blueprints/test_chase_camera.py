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
"""The M20 sim's chase camera leaves the world's tf as it was: the scene's root keeps its name, so the root -> robot chain nav looks up is unchanged."""

from pathlib import Path

import pytest

pytest.importorskip("pxr")

from dimos.packages.m20.blueprints.m20 import m20_sim
from dimos.packages.sim2.modules.camera.chase import ChaseCamera
from dimos.packages.sim2.protocols.scene import Environment
from dimos.packages.sim2.protocols.sim import SimWorld

_SCENE = """#usda 1.0
(
    defaultPrim = "room"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "room" {
    def Scope "spawns" {
        def Xform "robot" (prepend apiSchemas = ["DimosSpawnAPI"]) {
            double3 xformOp:translate = (1, 2, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Cube "volume" {
                uniform token purpose = "guide"
                double size = 1
                float3 xformOp:scale = (1, 1, 1)
                uniform token[] xformOpOrder = ["xformOp:scale"]
            }
        }
    }
}
"""


def _edges(env: Environment) -> set[tuple[str, str]]:
    world = SimWorld(env=env)
    try:
        return {(t.frame_id, t.child_frame_id) for t in world.static_transforms(ts=0.0)}
    finally:
        world.stop()


def test_chase_camera_keeps_the_worlds_tf(tmp_path: Path) -> None:
    path = tmp_path / "room.usda"
    path.write_text(_SCENE)
    env = Environment(path, "room/spawns/robot")
    solid = m20_sim(env, env.mounts.robot).solidify(choices={"ChaseCamera": "on"})
    world_env = next(atom.kwargs["env"] for atom in solid.blueprints if "env" in atom.kwargs)
    chase = next(atom for atom in solid.blueprints if atom.module is ChaseCamera)

    assert chase.kwargs["attached_to"] == "room"
    edges = _edges(world_env)
    assert edges == _edges(env)
    assert ("room", "robot") in edges
