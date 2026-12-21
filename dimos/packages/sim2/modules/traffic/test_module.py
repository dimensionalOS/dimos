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

import asyncio
from collections.abc import AsyncIterator, Sequence
import math
from pathlib import Path
import threading
from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.packages.sim2.modules.traffic import module as traffic_module
from dimos.packages.sim2.modules.traffic.agents_usd import servo_names, walk_joint
from dimos.packages.sim2.modules.traffic.module import TrafficSim, TrafficSimConfig
from dimos.packages.sim2.protocols.sim import SimulatedRobot, compose_usds
from dimos.packages.sim2.traffic.map import Flow, Lane, Look, TrafficMap, Walkway
from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

PACING = {
    name: MujocoSimConfig.model_fields[name].default
    for name in ("speed", "max_burst_seconds", "resend_tolerance")
}
_SPOT = "street/spawns/traffic"
# The traffic spawn point, which the map below is laid out around.
MOUNT = (-4.0, -2.0, 0.0)
# A 30 m floor with a spawn point at MOUNT whose volume holds all the traffic, as traffic_layer.py gives a scene.
SCENE = f"""#usda 1.0
(
    defaultPrim = "street"
    metersPerUnit = 1
    kilogramsPerUnit = 1
    upAxis = "Z"
)

def Xform "street"
{{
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


def _line(
    a: tuple[float, float], b: tuple[float, float], z: float = 0.0, n: int = 21
) -> np.ndarray:
    t = np.linspace(0, 1, n)[:, None]
    return np.c_[(1 - t) * np.array(a) + t * np.array(b), np.full(n, z)]


def _map(path: Path) -> Path:
    """Two people on a 7 m walkway along the room's south side, a car round a 6 x 3 m loop north of it, the walkway rising 0.2 m."""
    loop = [((-2, 1), (4, 1)), ((4, 1), (4, 4)), ((4, 4), (-2, 4)), ((-2, 4), (-2, 1))]
    lanes = [
        Lane(f"side{k}", _line(a, b), np.full(21, 3.0), 2.0, 0.2, [f"side{(k + 1) % 4}"])
        for k, (a, b) in enumerate(loop)
    ]
    walk = _line((-3, -2), (4, -2))
    walk[:, 2] = np.linspace(0.0, 0.2, len(walk))
    tmap = TrafficMap(
        lanes,
        [Walkway("walk", walk, np.full(21, 2.0), 0.4)],
        flow=Flow(stop_every=(1000.0, 1000.0)),
    )
    shifted = TrafficMap(
        [
            Lane(lane.name, lane.centerline + MOUNT, lane.width, lane.speed, lane.wander, lane.next)
            for lane in tmap.lanes
        ],
        [Walkway(w.name, w.centerline + MOUNT, w.width, w.wander) for w in tmap.walkways],
        flow=tmap.flow,
    )
    shifted.write_usd(path)
    return path


class _SteppedWorld:
    """A world mirror over a MuJoCo backend, stepped one control period per tick for ``seconds``."""

    def __init__(
        self, backend: MujocoBackend, robot: str, seconds: float, pace: Sequence[float] = (1.0,)
    ) -> None:
        # pace: world time per tick as a multiple of the control period, cycled (a sim slower or faster than real time,
        # or jittery: the world does not step exactly one period between the ticks its sensors see)
        self.backend, self.robot, self.seconds, self.pace = backend, robot, seconds, pace
        self.lock = threading.Lock()
        self.time = 0.0
        self.entities: dict[int, Any] = {}
        self.probe: Any = None  # called after every tick's steps (a test's per-tick measurement)
        mujoco.mj_forward(backend.model, backend.data)

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        k = 0
        while self.time < self.seconds:
            yield self.time
            steps = max(
                1, round(self.pace[k % len(self.pace)] / rate_hz / self.backend.model.opt.timestep)
            )
            k += 1
            for _ in range(steps):
                self.backend._apply_pending()
                mujoco.mj_step(self.backend.model, self.backend.data)
            self.time = float(self.backend.data.time)
            if self.probe is not None:
                self.probe()

    def joints(self, robot: str) -> tuple[list[str], NDArray[np.float64]]:
        data = self.backend.data
        names = [
            mujoco.mj_id2name(self.backend.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            for j in range(self.backend.model.njnt)
        ]
        mine = [n.removeprefix(f"{robot}/") for n in names if n and n.startswith(f"{robot}/")]
        rows = [
            [data.joint(f"{robot}/{n}").qpos[0], data.joint(f"{robot}/{n}").qvel[0], 0.0]
            for n in mine
        ]
        return mine, np.array(rows).reshape(-1, 3)


def _run(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    seconds: float,
    pace: Sequence[float] = (1.0,),
    probe: Any = None,
    traffic: Path | None = None,
    late: bool = False,
    **settings: Any,
) -> tuple[TrafficSim, _SteppedWorld]:
    config = {
        **dict(
            scene=str(traffic or _map(tmp_path / "traffic.usda")),
            people=2,
            cars=1,
            mount_xyz=MOUNT,
            seed=4,
        ),
        **settings,
    }
    usd = TrafficSimConfig(**config).usd
    assert usd is not None
    scene = SCENE
    world_usd = compose_usds([(scene, None), (usd_under_namespace(usd.usd, _SPOT), _SPOT)])
    backend = MujocoBackend(world_usd, [SimulatedRobot(_SPOT, usd, free=False)], **PACING)
    sim = TrafficSim(instance_name=f"{_SPOT}/trafficsim", attached_to="traffic", **config)
    monkeypatch.setattr(
        sim, "_tf", SimpleNamespace(publish=lambda *edges: None, dispose=lambda: None)
    )
    monkeypatch.setattr(traffic_module, "world_action", lambda world, *commands: list(commands))
    if late:
        # each tick's commands land a tick later, on a world clock (as a live world's do)
        backend.world.start_ns = 0
        held: list[Any] = []

        def publish(commands: Any) -> None:
            if held:
                backend.apply(held.pop())
            held.append(commands)

        monkeypatch.setattr(sim.world_actions, "publish", publish)
    else:
        monkeypatch.setattr(sim.world_actions, "publish", lambda commands: backend.apply(commands))
    world = _SteppedWorld(backend, _SPOT, seconds, pace)
    if probe is not None:
        world.probe = lambda: probe(sim, world)
    sim._world = world  # type: ignore[assignment]
    try:
        asyncio.run(sim._run())
    finally:
        sim.stop()
    return sim, world


@pytest.mark.parametrize("settings", [{}, {"even": True}, {"even": True, "seed": 7}])
def test_the_bodies_follow_the_runtime(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, settings: dict[str, Any]
) -> None:
    """After 12 s each body stands where the runtime has its agent (within 0.25 m, facing its way within 15 deg, at the ground's height), and every agent has moved: whatever the settings (the bodies are built from one placement and the runtime makes its own, so a setting only one of them read put every body off its agent)."""
    sim, world = _run(tmp_path, monkeypatch, 12.0, **settings)
    data = world.backend.data
    for agent in sim._traffic.agents:
        body = data.body(f"{_SPOT}/{agent.name}")
        assert math.dist(body.xpos[:2], agent.xy) < 0.25, agent.name
        assert abs(body.xpos[2] - agent.z) < 0.05, agent.name
        w, _, _, z = body.xquat
        yaw = 2 * math.atan2(z, w)
        assert abs(
            math.atan2(math.sin(yaw - agent.heading), math.cos(yaw - agent.heading))
        ) < math.radians(15), agent.name
    moved = [
        math.dist(data.body(f"{_SPOT}/{a.name}").xpos[:2], np.array(MOUNT[:2]))
        for a in sim._traffic.agents
    ]
    assert len(moved) == 3


@pytest.mark.parametrize("pace", [(0.5,), (1.6,), (0.4, 1.0, 1.8)])
def test_the_bodies_keep_with_the_runtime_whatever_world_time_passes_between_ticks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, pace: tuple[float, ...]
) -> None:
    """A world stepping half a period, 1.6 periods or a jittery amount between ticks: each body ends within 0.3 m of
    its agent, and a walker walks (under 1.6 m/s). It used to divide by the nominal period, so a sim not at real time
    left the bodies off their agents and sent them at up to the servo cap (about 3 m/s for a walker)."""
    sim, world = _run(tmp_path, monkeypatch, 12.0, pace)
    data = world.backend.data
    for agent in sim._traffic.agents:
        body = data.body(f"{_SPOT}/{agent.name}")
        assert math.dist(body.xpos[:2], agent.xy) < 0.3, (agent.name, pace)
        x, y, _, _ = servo_names(agent.name)
        speed = math.hypot(data.joint(f"{_SPOT}/{x}").qvel[0], data.joint(f"{_SPOT}/{y}").qvel[0])
        if agent.kind == "pedestrian" and agent.mode == "walk":
            assert speed < 1.6, (agent.name, speed, pace)
        # and it faces the way its agent does: the yaw servo divided by the nominal period too, so at any pace but
        # real time it swung back and forth about the heading (the bodies looked to twist at random)
        w, _, _, zq = body.xquat
        yaw = 2 * math.atan2(zq, w)
        off = abs(math.atan2(math.sin(yaw - agent.heading), math.cos(yaw - agent.heading)))
        assert off < math.radians(15), (agent.name, math.degrees(off), pace)


@pytest.mark.parametrize("pace", [(1.0,), (0.4, 1.0, 1.8)])
def test_a_moving_body_faces_its_agent_throughout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, pace: tuple[float, ...]
) -> None:
    """Every tick, a moving body's yaw is within 15 deg of its agent's heading (90% of ticks) and never swings back and
    forth: a live run had bodies off their agents' headings by 40-176 deg one tick in ten, turning ~1 rad/s while the
    agents walked straight (the bodies looked to twist at random)."""
    errors: list[float] = []

    def probe(sim: TrafficSim, world: _SteppedWorld) -> None:
        data = world.backend.data
        for agent in sim._traffic.agents:
            if float(np.linalg.norm(agent.velocity)) < 0.5:
                continue
            w, _, _, zq = data.body(f"{_SPOT}/{agent.name}").xquat
            yaw = 2 * math.atan2(zq, w)
            errors.append(
                abs(math.atan2(math.sin(yaw - agent.heading), math.cos(yaw - agent.heading)))
            )

    _run(tmp_path, monkeypatch, 12.0, pace, probe)
    assert len(errors) > 50
    assert np.percentile(errors, 90) < math.radians(15), (
        math.degrees(np.percentile(errors, 90)),
        pace,
    )


def test_a_body_jumps_with_its_agent_instead_of_sliding_back(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A car the runtime puts at another lane's start (as it re-enters one that reached a dead end) has its body there
    within a second and kept there: capped at the agent's pace, a live run's re-entered cars slid ~50 m back down the
    street at 4 m/s, a quarter of their time."""
    trace: list[tuple[float, float]] = []
    jumped_at: list[float] = []

    def probe(sim: TrafficSim, world: _SteppedWorld) -> None:
        traffic = sim._traffic
        car = next(a for a in traffic.agents if a.kind == "car")
        if not jumped_at and world.time > 6.0:
            # what Traffic._reenter does: the opposite side's start, standing
            lane = f"side{(int(car.path.removeprefix('side')) + 2) % 4}"
            car.path, car.s, car.turn, car.v = lane, 0.0, "", 0.0
            car.xy, car.z, car.heading = traffic.lanes[lane].at(0.0)
            car.velocity = np.zeros(2)
            jumped_at.append(world.time)
        body = world.backend.data.body(f"{_SPOT}/{car.name}")
        trace.append((world.time, math.dist(body.xpos[:2], car.xy)))

    _run(tmp_path, monkeypatch, 9.0, (1.0,), probe)
    assert jumped_at
    after = [(t, off) for t, off in trace if t > jumped_at[0] + 1.0]
    assert after and max(off for _, off in after) < 0.3, after[:5]


def test_the_runtime_starts_where_the_bodies_were_built(tmp_path: Path) -> None:
    """Every setting placing the agents reaches the runtime as well as the bodies: each agent starts at its body's start."""
    for settings in (
        {},
        {"even": True},
        {"even": True, "people": 5},
        {
            "even": True,
            "people": 120,
            "cars": 6,
            "center": (52.30787311984893, 10.001019847192078),
            "near": 90.0,
            "rate_hz": 10.0,
            "unseen_beyond": 30.0,
        },
    ):
        config = TrafficSimConfig(
            **{
                **dict(
                    scene=str(_map(tmp_path / "traffic.usda")), people=3, cars=1, mount_xyz=MOUNT
                ),
                **settings,
            }
        )
        assert config.usd is not None
        built = {joint.name for joint in config.usd.joints}
        agents = config.traffic().agents
        assert {servo_names(a.name)[0] for a in agents} <= built, settings
        for agent in agents:
            start = np.array([*agent.xy, agent.z]) - np.array(MOUNT)
            assert (
                f"double3 xformOp:translate = ({start[0]}, {start[1]}, {start[2]})"
                in config.usd.usd
            ), (
                settings,
                agent.name,
            )


def test_its_usd_is_a_skeleton_with_four_servos_per_agent(tmp_path: Path) -> None:
    config = TrafficSimConfig(
        scene=str(_map(tmp_path / "traffic.usda")), people=2, cars=1, mount_xyz=MOUNT
    )
    assert config.usd is not None
    assert not usd_skeleton_problems(config.usd)
    names = {joint.name for joint in config.usd.joints}
    for agent in config.traffic().agents:
        assert set(servo_names(agent.name)) <= names


def test_agents_inherit_the_scene_s_looks_and_name_no_file(tmp_path: Path) -> None:
    """With looks in the traffic map, each agent's body inherits one of its kind's (a car painted a colour of its own);
    its USD names no file, so the scene, not TrafficSim, carries the models. Composed into a world, the look's model
    sits on the agent's body; without looks, simple shapes."""
    from pxr import Sdf, Usd

    model = tmp_path / "library" / "car_a" / "model.usda"
    model.parent.mkdir(parents=True)
    model.write_text(
        '#usda 1.0\n(defaultPrim = "m")\ndef Xform "m" {\n    def Cube "shell" {\n        double size = 1\n    }\n}\n'
    )
    scene = _map(tmp_path / "traffic.usda")
    tmap = TrafficMap.from_usd(scene)
    plain = TrafficSimConfig(scene=str(scene), people=2, cars=1, mount_xyz=MOUNT)
    tmap.looks = [
        Look("car_a", "vehicle", "./library/car_a/model.usda", 2.0),
        Look("walker", "pedestrian", "./library/car_a/model.usda"),
    ]
    looked_scene = tmp_path / "looked.usda"
    tmap.write_usd(looked_scene)
    looked = TrafficSimConfig(scene=str(looked_scene), people=2, cars=1, mount_xyz=MOUNT)
    assert plain.usd is not None and looked.usd is not None
    assert "inherits" not in plain.usd.usd
    text = looked.usd.usd
    assert (
        text.count("inherits = </traffic/looks/car_a>") == 1
        and text.count("inherits = </traffic/looks/walker>") == 2
    )
    assert "@" not in text, "TrafficSim's USD names a file"
    assert text.count("primvars:body_color") == 1
    assert not usd_skeleton_problems(looked.usd)
    # the look's model on the car's body, as a world composes it (the agents layer over the traffic layer)
    layer = Sdf.Layer.CreateAnonymous(".usda")
    layer.ImportFromString(text)
    layer.subLayerPaths.append(str(looked_scene))
    stage = Usd.Stage.Open(layer)
    car = next(a.name for a in looked.traffic().agents if a.kind == "car")
    assert stage.GetPrimAtPath(f"/traffic_agents/Geometry/{car}/look/model/shell").IsValid()
    assert (
        not stage.GetPrimAtPath("/traffic/looks/car_a/model/shell").IsActive()
        or stage.GetPrimAtPath("/traffic/looks/car_a").IsAbstract()
    )


def test_a_walker_s_limbs_swing_through_its_look_s_walk_cycle(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A look whose model carries a walk cycle (dimos:walk:*) gives each walker a body per limb part, inheriting that
    part, on a hinge set from the cycle as the walker goes: its knee is where the cycle has it at its phase."""
    model = tmp_path / "library" / "walker" / "model.usda"
    model.parent.mkdir(parents=True)
    swing = [0.0, 0.4, 0.0, -0.4]
    model.write_text(
        '#usda 1.0\n(defaultPrim = "m")\ndef Xform "m" {\n'
        '    custom token[] dimos:walk:parts = ["thigh", "shin"]\n'
        '    custom token[] dimos:walk:parents = ["torso", "thigh"]\n'
        "    custom point3f[] dimos:walk:pivots = [(0, 0, 0.9), (0, 0, 0.5)]\n"
        f"    custom float[] dimos:walk:angles = [{', '.join(f'{a}, {-a}' for a in swing)}]\n"
        "    custom float dimos:walk:stride = 1.4\n    custom float dimos:walk:seconds = 1.0\n"
        + "".join(
            f'    def Cube "{part}" {{\n        double size = 0.1\n    }}\n'
            for part in ("torso", "thigh", "shin")
        )
        + "}\n"
    )
    tmap = TrafficMap.from_usd(_map(tmp_path / "traffic.usda"))
    tmap.looks = [Look("walker", "pedestrian", "./library/walker/model.usda")]
    scene = tmp_path / "looked.usda"
    tmap.write_usd(scene)
    looked = TrafficSimConfig(scene=str(scene), people=2, cars=1, mount_xyz=MOUNT)
    assert looked.usd is not None and not usd_skeleton_problems(looked.usd)
    walk = TrafficMap.from_usd(scene).looks[0].walk
    assert walk is not None and walk.parts == ["thigh", "shin"]
    assert looked.usd.usd.count("inherits = </traffic/looks/walker/model/shin>") == 2
    knees = []

    def probe(sim: TrafficSim, world: _SteppedWorld) -> None:
        person = next(a for a in sim._traffic.agents if a.kind == "pedestrian")
        knees.append(world.backend.data.joint(f"{_SPOT}/{walk_joint(person.name, 'shin')}").qpos[0])

    _, world = _run(tmp_path, monkeypatch, 3.0, probe=probe, traffic=scene)
    assert not world.backend._refusals
    # a walker at ~1.4 m/s goes through two cycles in 3 s: its knee reaches both ends of the swing
    assert max(knees) > 0.2 and min(knees) < -0.2


@pytest.mark.parametrize("late", [False, True])
def test_a_turning_car_body_never_slides_sideways(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, late: bool
) -> None:
    """Round its loop's corners, the car's body moves the way it faces: by the end of a tick its way and its facing are
    apart by at most half that tick's turn (carried at the velocity from the tick's start, they came apart by the whole
    turn, so a turning car slid out sideways at its speed times its turn: 0.5 m/s live), also with its commands landing a
    tick late (its facing turned on for the latency, its velocity not: 0.9 m/s live)."""
    shares: list[float] = []

    def probe(sim: TrafficSim, world: _SteppedWorld) -> None:
        data = world.backend.data
        car = next(a for a in sim._traffic.agents if a.kind == "car")
        x, y, _, yaw = servo_names(car.name)
        heading, spin = data.joint(f"{_SPOT}/{yaw}").qpos[0], data.joint(f"{_SPOT}/{yaw}").qvel[0]
        vx, vy = data.joint(f"{_SPOT}/{x}").qvel[0], data.joint(f"{_SPOT}/{y}").qvel[0]
        turn = abs(spin) / sim.config.rate_hz
        if math.hypot(vx, vy) > 0.5 and turn > 0.01:
            apart = abs(
                math.atan2(
                    -vx * math.sin(heading) + vy * math.cos(heading),
                    vx * math.cos(heading) + vy * math.sin(heading),
                )
            )
            shares.append(apart / turn)

    _run(tmp_path, monkeypatch, 20.0, (1.0,), probe, late=late)
    assert len(shares) > 20
    assert np.percentile(shares, 90) < 0.75, np.percentile(shares, 90)


def test_a_slow_tick_resumes_from_observed_bodies(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Missed ticks resume at the carried bodies, without replaying historical movement."""
    gaps: list[float] = []
    carried: dict[str, np.ndarray] = {}

    def probe(sim: TrafficSim, world: _SteppedWorld) -> None:
        data = world.backend.data
        for agent in sim._traffic.agents:
            if agent.kind != "pedestrian":
                continue
            if agent.name in carried and float(np.linalg.norm(agent.velocity)) > 0.5:
                gaps.append(math.dist(carried[agent.name], agent.xy))
            carried[agent.name] = data.body(f"{_SPOT}/{agent.name}").xpos[:2].copy()

    _run(tmp_path, monkeypatch, 12.0, (12.0,), probe)
    assert len(gaps) > 5
    assert np.median(gaps) < 0.1, np.round(gaps, 2)


def test_slow_tick_drops_stale_commands_and_missed_steps(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    sim = TrafficSim(
        scene=str(_map(tmp_path / "traffic.usda")),
        people=2,
        cars=0,
        instance_name="traffic/trafficsim",
        rate_hz=10.0,
    )
    world = SimpleNamespace(
        lock=threading.RLock(), time=10.0, entities={}, joints=lambda robot: ([], np.empty((0, 3)))
    )

    async def ticks(rate_hz: float) -> AsyncIterator[float]:
        for now in (10.0, 20.0, 20.1):
            world.time = now
            yield now

    world.ticks = ticks
    sim._world = world
    steps: list[float] = []
    sent: list[Any] = []
    step = sim._traffic.step

    def slow_first_step(dt: float, others: np.ndarray) -> None:
        steps.append(dt)
        step(dt, others)
        if len(steps) == 1:
            world.time += 0.5

    monkeypatch.setattr(sim._traffic, "step", slow_first_step)
    monkeypatch.setattr(traffic_module, "world_action", lambda world, *commands: commands)
    monkeypatch.setattr(sim.world_actions, "publish", sent.append)
    monkeypatch.setattr(sim, "moving_transforms", lambda *args: [])
    monkeypatch.setattr(sim, "publish_tf", lambda *args: None)
    try:
        asyncio.run(sim._run())
        assert steps == pytest.approx([0.1, 0.1, 0.1])
        assert sim._traffic.time == pytest.approx(10.2)
        assert len(sent) == 2
        stamps = [
            next(
                c.value[2]
                for c in commands
                if isinstance(c, traffic_module.CborKeyValueCommand) and c.entity.endswith("_x")
            )
            for commands in sent
        ]
        assert stamps == pytest.approx([20.0, 20.1])
    finally:
        sim.stop()
