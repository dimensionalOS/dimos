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

"""Counts a robot's collisions with people: commanded (cmd_vel) faster than ``min_speed`` while a person touches it, heading (top down) within ``max_angle_deg`` of the way to that person. A person walking into a robot standing still is no collision."""

from collections.abc import AsyncIterator
from dataclasses import asdict, dataclass
import math
import time
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.packages.sim2.protocols.sim import (
    TOUCHING_PEOPLE,
    SimulatedWorldSpec,
    WorldMirror,
)
from dimos.packages.sim2.protocols.world_msgs.WorldObservations import WorldObservations
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


@dataclass(frozen=True)
class Collision:
    wall_time: float
    world_time: float
    person: str
    # The robot's commanded top-down speed (m/s) and that command's angle off the way to the person (degrees), when it counted.
    speed: float
    angle_deg: float


class CollisionCounterConfig(ModuleConfig):
    # The robot's entity (its namespace).
    robot: str = "robot"
    # 1 mph: slower than this, a robot touching a person bumps no one.
    min_speed: float = 0.44704
    # Moving toward the person: within this of the way to them, top down.
    max_angle_deg: float = 90.0


class CollisionCounter(Module):
    """Each contact with a person counts once, the first moment it meets the rule; every collision is logged."""

    config: CollisionCounterConfig
    world: SimulatedWorldSpec
    world_observations: In[WorldObservations]
    # what the robot is told to do: a slow walk-through at a fast command is a collision, so the command decides, not the body's speed
    cmd_vel: In[Twist]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._world = WorldMirror()
        self._collisions: list[Collision] = []
        # The people touching the robot now, and those of them already counted.
        self._counted: set[str] = set()
        self._touching: set[str] = set()
        self._cmd: Twist | None = None

    async def main(self) -> AsyncIterator[None]:
        self._world.on_frame(self._on_frame)
        self.cmd_vel.subscribe(self._on_cmd)
        self._world.subscribe(self.world_observations, self.world.snapshot)
        yield
        self._world.close()

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = msg

    def _on_frame(self, world: WorldMirror) -> None:
        robot = world.entity(self.config.robot)
        if robot is None or robot.pose is None:
            return
        touching: dict[str, list[float]] = robot.cbor.get(TOUCHING_PEOPLE) or {}
        for person in touching.keys() - self._touching:
            logger.info(f"{person} touches {self.config.robot} (world time {world.time:.2f})")
        self._touching = set(touching)
        self._counted &= touching.keys()
        cmd = self._cmd
        bx, by = (cmd.linear.x, cmd.linear.y) if cmd is not None else (0.0, 0.0)
        # the command is in the robot's frame: turn it by the robot's yaw into the world's
        qx, qy, qz, qw = (float(v) for v in robot.pose[3:7])
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        vx, vy = bx * math.cos(yaw) - by * math.sin(yaw), bx * math.sin(yaw) + by * math.cos(yaw)
        speed = math.hypot(vx, vy)
        for person, at in touching.items():
            if person in self._counted or speed <= self.config.min_speed:
                continue
            dx, dy = at[0] - float(robot.pose[0]), at[1] - float(robot.pose[1])
            angle = abs(math.degrees(math.atan2(vx * dy - vy * dx, vx * dx + vy * dy)))
            if angle > self.config.max_angle_deg:
                continue
            self._counted.add(person)
            collision = Collision(time.time(), world.time, person, speed, angle)
            self._collisions.append(collision)
            logger.warning(
                f"collision {len(self._collisions)}: {self.config.robot} hit {person} at {speed:.2f} m/s, {angle:.0f} deg off the way to them (world time {world.time:.2f})"
            )

    @rpc
    def collisions(self) -> list[dict[str, Any]]:
        """Every collision so far, oldest first."""
        return [asdict(c) for c in self._collisions]
