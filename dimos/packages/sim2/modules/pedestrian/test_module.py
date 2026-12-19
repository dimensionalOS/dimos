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
from collections.abc import AsyncIterator, Callable
import math
import threading
from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
import pytest

# Its world is a USD layer, which MuJoCo reads only with mujoco-usd (none on Python 3.10 or linux-aarch64).
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.packages.sim2.modules.pedestrian import module as pedestrian_module
from dimos.packages.sim2.modules.pedestrian.demo.blueprint import PEDESTRIAN_ROOM
from dimos.packages.sim2.modules.pedestrian.module import (
    SERVOS,
    PedestrianSim,
    PedestrianSimConfig,
)
from dimos.packages.sim2.modules.view_sensor.ray_scene import RayScene
from dimos.packages.sim2.modules.view_sensor.world_shapes import read_world_shapes
from dimos.packages.sim2.protocols.sim import SimulatedRobot, compose_usds
from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
from dimos.utils.usd_utils.assets import resolve_usd_assets
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.skeleton import usd_skeleton_problems

# The module's defaults, as a backend is built with them.
PACING = {
    name: MujocoSimConfig.model_fields[name].default
    for name in ("speed", "max_burst_seconds", "resend_tolerance")
}

# A spawn point on the demo room's floor, 5.5 m of clear floor east of it.
_SPOT = "pedestrian_room/spawns/walker_a"


def _world() -> MujocoBackend:
    usd = PedestrianSimConfig().usd
    scene = resolve_usd_assets(PEDESTRIAN_ROOM.usd().usd, str(PEDESTRIAN_ROOM.path.parent))
    world = compose_usds([(scene, None), (usd_under_namespace(usd.usd, _SPOT), _SPOT)])
    return MujocoBackend(world, [SimulatedRobot(_SPOT, usd, free=False)], **PACING)


class _SteppedWorld:
    """A world mirror over a MuJoCo backend: each tick steps it one control period, applying what the walker commanded, until ``until`` holds."""

    def __init__(self, backend: MujocoBackend, until: Callable[["_SteppedWorld"], bool]) -> None:
        self.backend, self.until = backend, until
        self.lock = threading.Lock()
        self.time = 0.0
        mujoco.mj_forward(backend.model, backend.data)
        self.spawn = self.body.xpos[:2].copy()
        # Its body's (x, y, yaw) in its mount's frame (as its route is) after every physics step.
        self.track: list[tuple[float, float, float]] = []

    @property
    def body(self) -> Any:
        return self.backend.data.body(f"{_SPOT}/body")

    async def ticks(self, rate_hz: float) -> AsyncIterator[float]:
        backend = self.backend
        steps = round(1 / rate_hz / backend.model.opt.timestep)
        # A minute of world time at most, so a walker that never gets there fails rather than hangs.
        while not self.until(self) and self.time < 60.0:
            yield self.time
            for _ in range(steps):
                backend._apply_pending()
                mujoco.mj_step(backend.model, backend.data)
                x, y, _ = self.body.xpos
                w, _, _, z = self.body.xquat
                self.track.append(
                    (
                        float(x - self.spawn[0]),
                        float(y - self.spawn[1]),
                        2 * math.atan2(float(z), float(w)),
                    )
                )
            self.time = float(backend.data.time)

    def joints(self, robot: str) -> tuple[list[str], NDArray[np.float64]]:
        data = self.backend.data
        rows = [
            [data.joint(f"{robot}/{name}").qpos[0], data.joint(f"{robot}/{name}").qvel[0], 0.0]
            for name in SERVOS
        ]
        return list(SERVOS), np.array(rows)


def _walked(
    monkeypatch: pytest.MonkeyPatch,
    until: Callable[[_SteppedWorld], bool],
    **config: Any,
) -> tuple[_SteppedWorld, list[Any]]:
    """The module walking in the demo room's world on ``config`` until ``until`` holds: the world, and what it put on tf."""
    backend = _world()
    walker = PedestrianSim(instance_name=f"{_SPOT}/pedestriansim", attached_to="walker_a", **config)
    on_tf: list[Any] = []
    monkeypatch.setattr(
        walker,
        "_tf",
        SimpleNamespace(publish=lambda *edges: on_tf.extend(edges), dispose=lambda: None),
    )
    # The command goes straight to the backend, as the world applies a world_action.
    monkeypatch.setattr(pedestrian_module, "world_action", lambda world, command: command)
    monkeypatch.setattr(walker.world_actions, "publish", lambda command: backend.apply([command]))
    world = _SteppedWorld(backend, until)
    walker._world = world
    try:
        asyncio.run(walker._walk())
    finally:
        walker.stop()
    return world, on_tf


def _steps_near(
    track: list[tuple[float, float, float]], waypoint: tuple[float, float]
) -> list[int]:
    return [
        i
        for i, (x, y, _) in enumerate(track)
        if math.hypot(x - waypoint[0], y - waypoint[1]) <= 0.15
    ]


def test_it_walks_its_route_at_a_walking_pace_stands_at_the_end_and_walks_back(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Along the room's clear floor and back: it reaches the far end, walks at a person's pace in between without jumping, stands there ``pause`` s, then turns around and comes back."""
    far = (5.5, 0.0)
    config = PedestrianSimConfig().model_copy()

    # Until it is back where it started, after standing at the far end.
    def back_home(world: _SteppedWorld) -> bool:
        track = world.track
        return bool(_steps_near(track, far)) and math.hypot(*track[-1][:2]) < 0.15

    world, on_tf = _walked(monkeypatch, back_home, route=[(0.0, 0.0), far])
    track, dt = np.array(world.track), float(world.backend.model.opt.timestep)
    assert len(track) * dt < 2 * math.dist((0, 0), far) / config.speed + 3 * config.pause + 5.0
    arrived = _steps_near(world.track, far)[0]
    assert math.dist(track[arrived, :2], far) <= 0.15
    # It got there about as fast as a person walks it.
    assert arrived * dt < math.dist((0, 0), far) / config.speed + 2.0

    steps = np.linalg.norm(np.diff(track[:, :2], axis=0), axis=1)
    assert steps.max() <= 1.1 * config.speed * dt, "it moved further in one step than it walks"
    # Away from both ends (where it turns and slows), it walks at a person's pace in a straight line.
    middle = (track[1:, 0] > 1.5) & (track[1:, 0] < far[0] - 1.5)
    speeds = steps[middle] / dt
    assert middle.any() and 0.8 <= speeds.min() and speeds.max() <= 1.5
    assert np.abs(track[:arrived, 1]).max() < 0.05, "it wandered off the line to its waypoint"

    # At the far end it stands for its pause (stopped for at least pause s), then faces back.
    longest = run = 0
    for still in steps[arrived:] / dt < 0.01:
        run = run + 1 if still else 0
        longest = max(longest, run)
    assert longest * dt >= config.pause - 0.05
    assert abs(abs(track[-1, 2]) - math.pi) < 0.3, "it came back walking backward"

    # Its body went out on tf below its mount, each move of a servo its own edge.
    edges = {(edge.frame_id, edge.child_frame_id) for edge in on_tf}
    assert {edge.split("/")[-1] for _, edge in edges} == {"x_link", "y_link", "body"}


def test_a_route_it_does_not_loop_turns_its_corners_and_ends_at_its_last_waypoint(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    corner, last = (3.0, 0.0), (3.0, 2.0)

    # Until it has stood at the last waypoint a while.
    def settled(world: _SteppedWorld) -> bool:
        near = _steps_near(world.track, last)
        return len(near) * world.backend.model.opt.timestep > 3.0

    world, _ = _walked(monkeypatch, settled, route=[(0.0, 0.0), corner, last], loop=False)
    assert _steps_near(world.track, corner), "it cut its corner"
    x, y, yaw = world.track[-1]
    assert math.dist((x, y), last) <= PedestrianSimConfig().reach + 0.05
    assert abs(yaw - math.pi / 2) < 0.3


def test_a_lidar_s_rays_and_a_camera_s_view_see_it() -> None:
    """Rays cast as a sim lidar casts them (geom groups 0 and 3) at what rays see of the world (its shapes touch nothing, so physics has none of them) hit it head to feet where it stands, and its shapes are in the groups a camera draws."""
    backend = _world()
    model, data = backend.model, backend.data
    # Walked 2 m along its mount's x.
    data.joint(f"{_SPOT}/x").qpos[0] = 2.0
    mujoco.mj_forward(model, data)
    body = data.body(f"{_SPOT}/body")
    x, y, _ = body.xpos
    scene = RayScene.from_shapes(backend.shapes, data, (0, 3))
    # From just above the room's pedestal-top lidar spot, at its legs, torso and head.
    origin = np.array([0.0, 0.0, 0.6])
    heights = (0.3, 0.9, 1.2, 1.64)
    targets = np.array([[x, y, z] for z in heights])
    directions = targets - origin
    expected = np.linalg.norm(directions, axis=1)
    directions /= expected[:, None]
    distance, _ = scene.cast(origin, directions, 20.0)
    # Each ray stops on its near side, within its half depth of the line through its middle.
    assert np.all(distance > 0)
    assert np.all(expected - distance < 0.25) and np.all(distance < expected)

    # Its shapes touch nothing, so physics has none; rays see them, in a group a camera draws (MuJoCo shows 0-2), and opaque: its capsules and sphere, and its box as a mesh.
    assert not [g for g in range(model.ngeom) if model.geom_bodyid[g] == body.id]
    _, shapes = read_world_shapes(backend.shapes)
    its = shapes["geom_body"] == body.id
    assert np.count_nonzero(its) == 4
    assert np.all(shapes["geom_group"][its] <= 2) and np.all(shapes["geom_alpha"][its] > 0)


def test_its_usd_is_a_skeleton_and_drives_its_servos() -> None:
    config = PedestrianSimConfig(route=[(0.0, 0.0), (1.0, 0.0)])
    assert usd_skeleton_problems(config.usd) == []
    assert config.usd.root_link == "pedestrian/Geometry/anchor"
    with pytest.raises(ValueError, match="at least one waypoint"):
        PedestrianSimConfig(route=[])
