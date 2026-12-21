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

import pytest

from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.packages.sim2.modules.collisions.module import CollisionCounter
from dimos.packages.sim2.protocols.sim import TOUCHING_PEOPLE, WorldMirror, WorldWriter


def _frame(
    writer: WorldWriter, velocity: tuple[float, float], touching: dict[str, list[float]], t: float
) -> object:
    """A frame of the robot (facing +x) touching ``touching``; ``velocity`` is the body's own, not what it is told."""
    writer.body_state("robot", (0, 0, 0.5, 0, 0, 0, 1), (*velocity, 0, 0, 0, 0), (0,) * 6)
    writer.set("robot", TOUCHING_PEOPLE, touching)
    return writer.end_frame(t)


@pytest.fixture
def counted() -> tuple[CollisionCounter, WorldMirror, WorldWriter]:
    counter = CollisionCounter()
    world, writer = WorldMirror(), WorldWriter()
    writer.add("robot")
    world.on_frame(counter._on_frame)
    yield counter, world, writer
    counter.stop()


def test_walking_into_a_person_counts_once_per_contact(counted) -> None:
    counter, world, writer = counted
    ahead = {"p1": [1.0, 0.2, 1.0]}
    counter._on_cmd(Twist(linear=Vector3(1.0, 0.0, 0.0)))
    for t in (0.1, 0.2, 0.3):
        world.apply(_frame(writer, (1.0, 0.0), ahead, t))
    world.apply(_frame(writer, (1.0, 0.0), {}, 0.4))
    world.apply(_frame(writer, (1.0, 0.0), ahead, 0.5))
    hits = counter.collisions()
    assert [h["person"] for h in hits] == ["p1", "p1"]
    assert hits[0]["speed"] == pytest.approx(1.0)
    assert hits[0]["angle_deg"] == pytest.approx(11.3, abs=0.1)


def test_no_collision_when_slow_or_moving_away(counted) -> None:
    counter, world, writer = counted
    for cmd, person, t in (
        ((0.4, 0.0), "p1", 0.1),
        ((-1.0, 0.0), "p2", 0.2),
        ((0.0, 1.0), "p3", 0.3),
    ):
        counter._on_cmd(Twist(linear=Vector3(*cmd, 0.0)))
        world.apply(
            _frame(writer, (1.0, 0.0), {person: [1.0, -0.1 if person == "p3" else 0.0, 1.0]}, t)
        )
    assert counter.collisions() == []


def test_a_fast_command_counts_though_the_body_creeps_through(counted) -> None:
    counter, world, writer = counted
    counter._on_cmd(Twist(linear=Vector3(1.2, 0.0, 0.0)))
    world.apply(_frame(writer, (0.1, 0.0), {"p1": [1.0, 0.0, 1.0]}, 0.1))
    hits = counter.collisions()
    assert [h["person"] for h in hits] == ["p1"]
    assert hits[0]["speed"] == pytest.approx(1.2)
