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

from collections.abc import Iterator
import math
from pathlib import Path
import re
import shutil

import numpy as np
import pytest

pytest.importorskip("pxr")

from dimos.packages.sim2.protocols.scene import scene_usd
from dimos.packages.sim2.protocols.scenes import DIMSIM_ROOM
from dimos.packages.sim2.protocols.sim import (
    GRAVITY,
    ODOM_FRAME,
    REFUSED,
    JointCommand,
    SimulatedRobot,
    WorldMirror,
    compose_usds,
)
from dimos.packages.sim2_dimsim.modules.dimsim import backend as dimsim_backend
from dimos.packages.sim2_dimsim.modules.dimsim.backend import WORLD_DIR, DimSimBackend
from dimos.packages.sim2_dimsim.modules.dimsim.module import DimSimSim, DimSimSimConfig
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.layers import usd_under_namespace

TIMESTEP = DimSimSimConfig.model_fields["timestep"].default
# The module's defaults, as a backend is built with them.
PACING = {
    name: DimSimSimConfig.model_fields[name].default for name in ("speed", "max_burst_seconds")
}
# The most steps one step() takes.
BURST = int(PACING["max_burst_seconds"] / TIMESTEP)
# The room's spawn point the bot mounts on, and so the bot's namespace and robot id.
BOT = "dimsim_room/spawns/go2"
SERVOS = ("x", "y", "yaw")
BOT_USD = Path(__file__).parent / "assets" / "planar_bot.usda"


def _needs_dimsim() -> None:
    if shutil.which("deno") is None:
        pytest.skip("the dimsim world runs on Deno, which is not installed")


class _Clock:
    """The backend's wall clock, moved by the test."""

    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now


class _Stepped:
    """Steps the world exactly through step(), moving its clock a burst at a time."""

    def __init__(self, backend: DimSimBackend, clock: _Clock) -> None:
        self.backend, self.clock, self.world = backend, clock, WorldMirror()
        self.stepped = 0
        self.step(0)

    def drive(self, vx: float, vy: float, wz: float) -> None:
        self.backend.apply(
            [JointCommand(BOT, SERVOS, velocity=(vx, vy, wz), kp=(0.0,) * 3, kd=(400.0,) * 3)]
        )

    def step(self, steps: int = 1) -> WorldMirror:
        if not steps:
            self.world.apply(self.backend.frame())
        burst = BURST
        for start in range(0, steps, burst):
            taken = min(burst, steps - start)
            # half a step past the due time, so the backend's floor of the elapsed steps is exactly `taken`
            self.clock.now = (self.stepped + taken + 0.5) * TIMESTEP / PACING["speed"]
            self.world.apply(self.backend.step())
            self.stepped += taken
        return self.world

    def pose(self, name: str) -> list[float]:
        entity = self.world.entity(name)
        assert entity is not None and entity.pose is not None
        return list(entity.pose.tolist())

    def servos(self) -> dict[str, tuple[float, float]]:
        names, rows = self.world.joints(BOT)
        return {name: (float(row[0]), float(row[1])) for name, row in zip(names, rows, strict=True)}


def _world() -> tuple[UsdModel, SimulatedRobot]:
    bot = UsdModel.from_file(BOT_USD)
    served = usd_under_namespace(resolve_usd_assets(bot.usd, str(bot.asset_root)), BOT)
    world = compose_usds(
        [
            (resolve_usd_assets(scene_usd(DIMSIM_ROOM).usd, str(DIMSIM_ROOM.parent)), None),
            (served, BOT),
        ]
    )
    return world, SimulatedRobot(BOT, bot, odom_frame=f"{BOT}/odom", free=False)


@pytest.fixture
def backend(monkeypatch: pytest.MonkeyPatch) -> Iterator[_Stepped]:
    _needs_dimsim()
    clock = _Clock()
    monkeypatch.setattr(dimsim_backend, "time", clock)
    world, robot = _world()
    engine = DimSimBackend(world, [robot], timestep=TIMESTEP, **PACING)
    yield _Stepped(engine, clock)
    engine.close()


def test_the_world_holds_the_robot_on_its_mount_and_refuses_what_its_servos_cannot_do(
    backend: _Stepped,
) -> None:
    world = backend.step(5)
    assert world.entity("world").cbor["backend"] == "dimsim"  # type: ignore[union-attr]
    assert world.entity(BOT).cbor[ODOM_FRAME] == f"{BOT}/odom"  # type: ignore[union-attr]
    # Its root is the anchor its servos move off, which stays on the mount.
    assert backend.pose(BOT)[:3] == pytest.approx([0.0, 0.0, 0.35], abs=1e-6)
    assert backend.pose("crate")[:3] == pytest.approx([1.5, 0.0, 0.2], abs=0.02)
    assert sorted(backend.servos()) == sorted(SERVOS)

    backend.backend.apply([JointCommand(BOT, ("neck",), velocity=(1.0,))])
    backend.backend.apply([JointCommand(BOT, ("x",), position=(1.0,), kp=(10.0,))])
    backend.step()
    assert any(REFUSED in entity.cbor for entity in backend.world.entities.values())


def test_driven_forward_it_pushes_the_crate_which_comes_to_rest_once_it_stops(
    backend: _Stepped,
) -> None:
    backend.drive(1.0, 0.0, 0.0)
    backend.step(70)
    crate = backend.world.entity("crate")
    assert crate is not None and crate.velocity is not None
    assert crate.velocity[0] > 0.1, "the pushed crate sent no velocity"
    backend.step(30)
    servos = backend.servos()
    assert servos["x"][0] > 0.6
    # Slowed by the crate it pushes, never faster than commanded.
    assert 0.0 < servos["x"][1] <= 1.0 + 1e-6
    assert backend.pose("crate")[0] > 1.6, "the crate was not pushed"

    backend.drive(0.0, 0.0, 0.0)
    backend.step(800)
    crate = backend.world.entity("crate")
    assert crate is not None and crate.velocity is not None
    assert crate.velocity.tolist() == pytest.approx([0.0] * 6, abs=1e-3)
    assert backend.servos()["x"][1] == pytest.approx(0.0, abs=1e-3)


def test_a_turn_reads_on_its_yaw_servo_in_whole_turns_and_its_slides_stay_on_the_mount_axes(
    backend: _Stepped,
) -> None:
    backend.drive(0.0, 0.0, 0.5)
    backend.step(50)
    yaw, rate = backend.servos()["yaw"]
    assert yaw == pytest.approx(0.5 * 50 * TIMESTEP, abs=1e-3)
    assert rate == pytest.approx(0.5, abs=1e-3)
    backend.drive(0.0, 0.0, 2.0)
    backend.step(round(2 * math.pi / 2.0 / TIMESTEP) + 10)
    assert backend.servos()["yaw"][0] > 2 * math.pi
    assert np.isfinite(backend.pose(BOT)).all()

    # Turned, its y servo still slides along the mount's y.
    backend.drive(0.0, -0.5, 0.0)
    backend.step(50)
    servos = backend.servos()
    assert servos["y"][0] == pytest.approx(-0.5, abs=0.05)
    assert servos["x"][0] == pytest.approx(0.0, abs=0.01)


def test_its_box_keeps_the_height_its_servos_hold_it_at(backend: _Stepped) -> None:
    start = backend.backend._call({"op": "step", "steps": 0})["entities"][BOT]["pos"][2]
    backend.drive(1.0, 0.0, 0.0)
    backend.backend._apply_pending()
    moved = backend.backend._call({"op": "step", "steps": 50})["entities"][BOT]
    assert moved["pos"][0] > 0.5
    assert moved["pos"][2] == pytest.approx(start, abs=1e-6), "it settled where no servo moves it"


def test_a_wall_stops_it(backend: _Stepped) -> None:
    """Driven at the room's north wall, whose face is 3 m off, it stops against the wall instead of passing through."""
    backend.drive(0.0, 1.0, 0.0)
    backend.step(250)
    # The wall's face, less the box's half width and the character controller's offset, as DimSim sets it.
    character = (WORLD_DIR / "world.ts").read_text()
    offset = float(re.search(r"CONTROLLER_OFFSET = ([\d.]+)", character)[1])  # type: ignore[index]
    assert backend.servos()["y"][0] == pytest.approx(3.0 - 0.2 - offset, abs=0.06)


def test_a_robot_without_planar_servos_is_refused_and_a_stop_before_it_is_built_ends_the_wait() -> (
    None
):
    # _run waits on this in a thread, and cancelling the task cannot reach a blocked wait.
    sim = DimSimSim()
    sim.stop()
    assert sim._built.is_set(), "a thread in _built.wait would never return"

    _needs_dimsim()
    toy = UsdModel.from_layer(
        '#usda 1.0\n(\n    defaultPrim = "bot"\n)\ndef Xform "bot" {\n'
        '    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {\n'
        "        float physics:mass = 5\n        double size = 0.4\n    }\n}\n"
    )
    room = resolve_usd_assets(scene_usd(DIMSIM_ROOM).usd, str(DIMSIM_ROOM.parent))
    composed = compose_usds([(room, None), (usd_under_namespace(toy.usd, BOT), BOT)])
    with pytest.raises(ValueError, match="three servos"):
        DimSimBackend(composed, [SimulatedRobot(BOT, toy)], timestep=TIMESTEP, **PACING)


def test_a_frame_rides_the_turned_body_which_is_then_reported_and_the_world_names_its_gravity(
    backend: _Stepped,
) -> None:
    engine = backend.backend
    # The anchor is the robot's still root; the box rides the body its turn moves.
    assert engine.frame_on_body(f"{BOT}/anchor") == (BOT, pytest.approx([0, 0, 0, 0, 0, 0, 1]))
    link, on_body = engine.frame_on_body(f"{BOT}/box")
    assert link == f"{BOT}/base"
    assert on_body == pytest.approx([0, 0, 0, 0, 0, 0, 1])
    with pytest.raises(ValueError, match="slide"):
        engine.frame_on_body(f"{BOT}/x_link")
    with pytest.raises(KeyError):
        engine.frame_on_body(f"{BOT}/nowhere")

    backend.drive(1.0, 0.0, 0.5)
    backend.step(25)
    pose = backend.pose(link)
    servos = backend.servos()
    assert pose[:2] == pytest.approx([servos["x"][0], servos["y"][0]], abs=1e-3)
    assert 2 * math.atan2(pose[5], pose[6]) == pytest.approx(servos["yaw"][0], abs=1e-3)
    velocity = backend.world.entity(link).velocity  # type: ignore[union-attr]
    assert velocity is not None and velocity[5] == pytest.approx(0.5, abs=1e-3)
    gravity = backend.world.entity("world").cbor[GRAVITY]  # type: ignore[union-attr]
    assert gravity == pytest.approx([0.0, 0.0, -9.81])


def test_each_step_falls_due_a_timestep_apart_and_a_stall_past_a_burst_is_dropped(
    backend: _Stepped,
) -> None:
    engine, clock = backend.backend, backend.clock
    engine.restart_clock()
    due = engine.next_step_at
    assert due == pytest.approx(clock.now + TIMESTEP)
    clock.now = due
    before = engine._time
    engine.step()
    assert engine._time == pytest.approx(before + TIMESTEP)
    assert engine.next_step_at == pytest.approx(due + TIMESTEP)
    # Stalled for a second: one burst is taken and the rest dropped, the next step a timestep from now.
    clock.now += 1.0
    engine.step()
    assert engine._time == pytest.approx(before + (1 + BURST) * TIMESTEP)
    assert engine.next_step_at == pytest.approx(clock.now + TIMESTEP)
