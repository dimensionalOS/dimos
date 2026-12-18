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

"""A simulated pedestrian: a person-sized body the world moves along a route of waypoints, so a robot's lidar and cameras see someone walking about."""

import asyncio
from collections.abc import AsyncIterator
from functools import cached_property
import math
from pathlib import Path

from pydantic import Field, model_validator

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.packages.sim2.protocols.drives import usd_drives
from dimos.packages.sim2.protocols.sim import (
    JointCommand,
    SimSensor,
    SimSensorConfig,
    SimulatedRobot,
    world_action,
)
from dimos.packages.sim2.protocols.world_msgs.WorldAction import WorldAction
from dimos.robot.assets.model import UsdModel

# The servos that move its body: along its mount's x and y, and about its up axis.
SERVOS = ("x", "y", "yaw")


class PedestrianSimConfig(SimSensorConfig):
    # A 1.75 m person on x, y and yaw velocity servos, its origin on the floor between its feet.
    usd: UsdModel = Field(
        default_factory=lambda: UsdModel.from_file(Path(__file__).parent / "pedestrian.usda")
    )
    # The waypoints it walks through (x, y in m), in its mount's frame, where it stands at the start: route[0] is usually (0, 0).
    route: list[tuple[float, float]] = [(0.0, 0.0)]
    # Its walking pace in m/s: a typical adult's.
    speed: float = 1.3
    # Seconds it stands at each end of its route before walking on.
    pause: float = 2.0
    # True: it walks the route there and back again for as long as it runs; False: it stops at the last waypoint.
    loop: bool = True
    # Fastest it turns, in rad/s: about the half turn a person makes in a second and a half at a route's end.
    turn_rate: float = 2.0
    # Within this many meters of a waypoint it slows (in proportion to what is left), as a person does over their last step.
    slow_within: float = 0.5
    # Within this many meters of a waypoint it has reached it.
    reach: float = 0.1
    # How often it reads its servos and commands them.
    control_rate_hz: float = 50.0

    @model_validator(mode="after")
    def _a_route_to_walk(self) -> "PedestrianSimConfig":
        if not self.route:
            raise ValueError("a pedestrian's route needs at least one waypoint")
        if self.speed <= 0 or self.turn_rate <= 0:
            raise ValueError("a pedestrian's speed and turn_rate must be positive")
        return self


class RouteWalk:
    """Where a walker is on its route (the waypoint it heads for, which way along the route it goes, until when it stands) and the velocity that walks it on."""

    def __init__(self, config: PedestrianSimConfig) -> None:
        self.config = config
        self.target = 0
        self.direction = 1
        self.standing_until: float | None = None
        # Stopped for good at the last waypoint of a route it does not loop.
        self.done = False
        # Its first arrival is where it starts, not an end it walked to, so it does not stand there.
        self._walked = False

    def velocity(
        self, x: float, y: float, yaw: float, now: float, period: float
    ) -> tuple[float, float, float]:
        """The velocity (along its mount's x and y, and its yaw rate) that walks a body at ``x``, ``y`` facing ``yaw`` on toward its waypoint at time ``now`` (s), commanded every ``period`` s."""
        config = self.config
        if self.done:
            return (0.0, 0.0, 0.0)
        if self.standing_until is not None:
            if now < self.standing_until:
                return (0.0, 0.0, 0.0)
            self.standing_until = None
            self._advance()
            if self.done:
                return (0.0, 0.0, 0.0)
        to_x, to_y = config.route[self.target]
        distance = math.hypot(to_x - x, to_y - y)
        if distance <= config.reach:
            if self._at_an_end() and self._walked:
                self.standing_until = now + config.pause
                return (0.0, 0.0, 0.0)
            self._walked = True
            self._advance()
            if self.done:
                return (0.0, 0.0, 0.0)
            to_x, to_y = config.route[self.target]
            distance = math.hypot(to_x - x, to_y - y)
        self._walked = True
        turn = _wrapped(math.atan2(to_y - y, to_x - x) - yaw)
        # Turns by what is left this tick, no faster than turn_rate.
        yaw_rate = max(-config.turn_rate, min(config.turn_rate, turn / period))
        # Forward only, and only as far as it faces the waypoint: facing away, it turns on the spot.
        pace = config.speed * min(1.0, distance / config.slow_within) * max(0.0, math.cos(turn))
        return (pace * math.cos(yaw), pace * math.sin(yaw), yaw_rate)

    def _at_an_end(self) -> bool:
        return self.target in (0, len(self.config.route) - 1)

    def _advance(self) -> None:
        """On to the next waypoint, turning back at an end of a looped route and stopping at the end of one that is not."""
        last = len(self.config.route) - 1
        if last == 0:
            self.done = not self.config.loop
            return
        following = self.target + self.direction
        if 0 <= following <= last:
            self.target = following
        elif self.config.loop:
            self.direction = -self.direction
            self.target += self.direction
        else:
            self.done = True


def _wrapped(angle: float) -> float:
    """``angle`` in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class PedestrianSim(SimSensor):
    """A person the world moves along ``route`` from the mount it stands on: it turns toward each waypoint, walks there at ``speed``, slows as it arrives, and stands ``pause`` s at each end; it touches nothing (sensors see it; walls, the ground and robots don't stop it), so a robot has to sense it to keep clear."""

    config: PedestrianSimConfig
    world_actions: Out[WorldAction]

    @rpc
    def simulated_robot(self) -> SimulatedRobot:
        # Its anchor is welded to its mount, and its servos alone move it.
        return SimulatedRobot(self.namespace, self.config.usd, free=False)

    async def main(self) -> AsyncIterator[None]:
        self._world = self.mirror_world()
        walking = asyncio.create_task(self._walk())
        yield
        walking.cancel()

    @cached_property
    def _gains(self) -> tuple[float, ...]:
        """Each servo's damping: a velocity servo, so all its gain is on velocity."""
        drives = usd_drives(self.config.usd.usd, self.config.usd.asset_root)
        return tuple(drives[name][1] for name in SERVOS)

    async def _walk(self) -> None:
        robot, walk = self.namespace, RouteWalk(self.config)
        period = 1.0 / self.config.control_rate_hz
        async for _ in self._world.ticks(self.config.control_rate_hz):
            with self._world.lock:
                names, rows = self._world.joints(robot)
                now = self._world.time
            positions = {name: float(row[0]) for name, row in zip(names, rows, strict=True)}
            x, y, yaw = (positions.get(servo, 0.0) for servo in SERVOS)
            command = JointCommand(
                robot,
                SERVOS,
                velocity=walk.velocity(x, y, yaw, now, period),
                kp=(0.0,) * len(SERVOS),
                kd=self._gains,
            )
            self.world_actions.publish(world_action(self._world, command))
            # Its body on tf where the world has it, below its mount.
            self.tfbuffer.publish(*self.moving_transforms(positions, now))
