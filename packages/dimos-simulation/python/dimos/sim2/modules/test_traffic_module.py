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
from types import SimpleNamespace
from typing import cast

import numpy as np
import pytest

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.constants import WORLD_ID, WORLD_PATH
from dimos.sim2.description import compose_usds
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.modules.traffic import TrafficSim, TrafficSimConfig, _Mover, _settings, placed
from dimos.sim2.mujoco.test_backend import STEP_NS, Stepped
from dimos.sim2.physics.interface import named_action
from dimos.sim2.state import POSITION, body_names, body_rows, entity_paths, joint_names
from dimos.sim2.traffic.map import Flow, Lane, TrafficMap, Walkway
from dimos.simulation.sim_world.body import COLLISION_GROUP
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

SPOT = "street/spawns/traffic"
# The traffic spawn point, which the map below is laid out around.
MOUNT = (-4.0, -2.0, 0.0)
RATE_HZ = 20.0


def _scene(traffic: str = "") -> str:
    """A 30 m floor with a spawn point at MOUNT whose volume holds all the traffic, referencing ``traffic`` (a traffic map layer) as a scene's traffic scope."""
    scope = (
        f'def Scope "traffic" (\n prepend references = @{traffic}@\n)\n{{\n}}\n' if traffic else ""
    )
    return f"""#usda 1.0
(
    defaultPrim = "street"
    metersPerUnit = 1
    kilogramsPerUnit = 1
    upAxis = "Z"
)

def Xform "street"
{{
    {scope}
    def Cube "floor" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        double size = 1
        double3 xformOp:translate = (0, 0, -0.5)
        float3 xformOp:scale = (30, 30, 1)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}

    def Scope "spawns"
    {{
        def Xform "traffic" (
            prepend apiSchemas = ["DimosSpawnAPI"]
        )
        {{
            double3 xformOp:translate = {MOUNT}
            uniform token[] xformOpOrder = ["xformOp:translate"]

            def Cube "volume"
            {{
                uniform token purpose = "guide"
                double size = 1
                double3 xformOp:translate = (1, 1, 2)
                float3 xformOp:scale = (20, 20, 4)
                uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
            }}
        }}
    }}
}}
"""


def _line(a: tuple[float, float], b: tuple[float, float], n: int = 21) -> np.ndarray:
    t = np.linspace(0, 1, n)[:, None]
    line: np.ndarray = np.c_[(1 - t) * np.array(a) + t * np.array(b), np.zeros(n)]
    return line


def _scene_file(folder: Path) -> Path:
    """People on a 7 m walkway along the room's south side, rising 0.2 m, and cars round a 6 x 3 m loop north of it, in a scene whose traffic spawn point is at MOUNT."""
    loop = [((-2, 1), (4, 1)), ((4, 1), (4, 4)), ((4, 4), (-2, 4)), ((-2, 4), (-2, 1))]
    lanes = [
        Lane(f"side{k}", _line(a, b) + MOUNT, np.full(21, 3.0), 2.0, 0.2, [f"side{(k + 1) % 4}"])
        for k, (a, b) in enumerate(loop)
    ]
    walk = _line((-3, -2), (4, -2))
    walk[:, 2] = np.linspace(0.0, 0.2, len(walk))
    TrafficMap(
        lanes,
        [Walkway("walk", walk + MOUNT, np.full(21, 2.0), 0.4)],
        flow=Flow(stop_every=(1000.0, 1000.0)),
    ).write_usd(folder / "traffic.usda")
    scene = folder / "scene.usda"
    scene.write_text(_scene("./traffic.usda"))
    return scene


@pytest.fixture
def config(tmp_path: Path) -> TrafficSimConfig:
    # Validated from its settings alone, as a blueprint's config is: its usd is generated from them.
    return TrafficSimConfig.model_validate(
        {
            "scene": str(_scene_file(tmp_path)),
            "mount_frame": SPOT,
            "people": 2,
            "cars": 1,
            "seed": 4,
            "rate_hz": RATE_HZ,
        }
    )


def test_the_agents_usd_is_a_skeleton_with_a_body_per_agent(config: TrafficSimConfig) -> None:
    assert usd_skeleton_problems(config.usd) == []
    runtime = placed(_settings(config.model_dump(exclude={"usd"})))
    # The mount is read from the scene's spawn point.
    assert runtime.mount == pytest.approx(MOUNT)
    for agent in runtime.traffic.agents:
        assert f'def Xform "{agent.name}"' in config.usd.usd


def _world(config: TrafficSimConfig) -> Stepped:
    usd = config.usd
    composed = compose_usds([(_scene(), None), (usd_under_namespace(usd.usd, SPOT), SPOT)])
    return Stepped(UsdModel.from_layer(composed.usd), [SimulatedRobot(SPOT, usd, kinematic=True)])


def _owner(config: TrafficSimConfig) -> TrafficSim:
    """What a mover reads of its TrafficSim, without the module's transports."""
    return cast(
        "TrafficSim",
        SimpleNamespace(
            config=config,
            _placed=placed(_settings(config.model_dump(exclude={"usd"}))),
            namespace=SPOT,
            ticks=0,
        ),
    )


def test_bodies_follow_the_runtime_as_its_people_walk_and_its_car_drives(
    config: TrafficSimConfig,
) -> None:
    backend = _world(config)
    owner = _owner(config)
    mover = _Mover(owner)
    traffic = mover.traffic
    start = traffic.states()[:, :2].copy()
    steps = round(1 / RATE_HZ / (STEP_NS / 1e9))
    for _ in range(round(8 * RATE_HZ)):
        frame = backend.frame()
        action = mover.tick(WorldState.lcm_decode(frame.lcm_encode()))
        assert action is not None
        joint_commands, cbor_commands = named_action(
            action, {WORLD_ID: WORLD_PATH, **entity_paths(frame)}
        )
        backend.apply_action(joint_commands, cbor_commands)
        backend.advance(steps)
    frame = backend.frame()
    rows = dict(zip(body_names(frame), body_rows(frame), strict=True))
    states = traffic.states()
    # Everyone has moved on, and each body is where the runtime has its agent (carried on at its velocity since the last tick).
    assert np.linalg.norm(states[:, :2] - start, axis=1).min() > 1.0
    for agent, state in zip(traffic.agents, states, strict=True):
        body = next(row for name, row in rows.items() if name.rpartition("/")[2] == agent.name)
        carried = state[:2] + state[4:6] / RATE_HZ
        assert body[POSITION][:2] == pytest.approx(carried, abs=0.05)
        assert body[POSITION][2] == pytest.approx(state[2], abs=0.05)
    # Posed, not jointed: the traffic adds no joint to the world.
    assert not any(name.startswith(f"{SPOT}/") for name in joint_names(frame))


def test_the_robots_in_the_world_are_kept_clear_of(config: TrafficSimConfig) -> None:
    backend = _world(config)
    mover = _Mover(_owner(config))
    # The traffic itself is a robot of the world (its layout says so) but never one it keeps clear of.
    assert mover._robots(backend.frame()).shape == (0, 5)


def test_the_agents_touch_nothing_and_are_in_the_collision_group_a_lidar_casts(
    config: TrafficSimConfig,
) -> None:
    model = _world(config).model
    agents = [geom for geom in range(model.ngeom) if model.geom_bodyid[geom] > 0]
    assert agents
    assert set(model.geom_contype[agents]) == set(model.geom_conaffinity[agents]) == {0}
    assert set(model.geom_group[agents]) == {COLLISION_GROUP}


def test_posed_bodies_carry_on_at_their_velocity_only_as_long_as_they_were_told(
    config: TrafficSimConfig,
) -> None:
    backend = _world(config)
    mover = _Mover(_owner(config))
    frame = backend.frame()
    action = mover.tick(frame)
    assert action is not None
    backend.apply_action(*named_action(action, {WORLD_ID: WORLD_PATH, **entity_paths(frame)}))
    car = next(a for a in mover.traffic.agents if a.kind == "car")
    path = mover.paths[car.name]

    def where() -> np.ndarray:
        rows = dict(zip(body_names(backend.frame()), body_rows(backend.frame()), strict=True))
        return rows[path][POSITION].copy()

    start = where()
    carry_steps = round(config.command_ttl_s / (STEP_NS / 1e9))
    backend.advance(carry_steps)
    carried = where()
    assert carried[:2] == pytest.approx(start[:2] + car.velocity * config.command_ttl_s, abs=0.01)
    # past its for_s it stands where it got to
    backend.advance(carry_steps)
    assert where() == pytest.approx(carried)
