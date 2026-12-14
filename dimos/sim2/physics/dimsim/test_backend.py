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

"""Real Rapier checks using Jeff's room and three-servo USD fixture."""

from collections.abc import Iterator
import math
from pathlib import Path

import numpy as np
import pytest

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import compose_usds
from dimos.sim2.physics.dimsim.backend import DimSimBackend
from dimos.sim2.physics.interface import PhysicsBackend
from dimos.utils.usd_utils.layers import usd_under_namespace

FIXTURES = Path(__file__).with_name("fixtures")
BOT = "dimsim_room/spawns/go2"
CRATE = "dimsim_room/Props/crate"
pytestmark = pytest.mark.self_hosted


@pytest.fixture
def room() -> UsdModel:
    bot = usd_under_namespace((FIXTURES / "planar_bot.usda").read_text(), BOT)
    return compose_usds([(bot, BOT), ((FIXTURES / "room.usda").read_text(), None)])


@pytest.fixture
def backend(room: UsdModel) -> Iterator[PhysicsBackend]:
    backend = DimSimBackend(robots=(BOT,))
    backend.load(room, 20_000_000)
    try:
        yield backend
    finally:
        backend.close()


def drive(backend: PhysicsBackend, *values: float) -> None:
    command = JointCommand(
        joint_names_length=3,
        joint_names=list(backend.joint_ids),
        interface_name="velocity",
        values_length=3,
        values=list(values),
    )
    backend.apply_action([command], [])


def test_push_hold_and_restore(backend: PhysicsBackend) -> None:
    index = backend.body_ids.index(CRATE)
    initial = backend.read_bodies()
    assert initial[index, :3] == pytest.approx([1.5, 0, 0.2])
    drive(backend, 1, 0, 0)
    for _ in range(100):
        backend.step()
    state = backend.read_bodies()
    assert state[index, 0] > 1.6
    assert initial[index, 0] == 1.5
    joints = backend.read_joints(backend.joint_ids)
    assert joints.position[0] > 0.6
    assert 0 < joints.velocity[0] <= 1.00001
    backend.hold(backend.joint_ids)
    for _ in range(500):
        backend.step()
    assert backend.read_bodies()[index, 7:13] == pytest.approx(np.zeros(6), abs=1e-3)
    assert backend.read_joints(backend.joint_ids).velocity == pytest.approx([0, 0, 0], abs=0.001)
    backend.reset()
    np.testing.assert_array_equal(initial, backend.read_bodies())


def test_unwrapped_yaw_and_wall(backend: PhysicsBackend) -> None:
    drive(backend, 0, 0, 2)
    for _ in range(170):
        backend.step()
    joints = backend.read_joints(backend.joint_ids)
    assert joints.position[2] > 2 * math.pi
    assert joints.velocity[2] == pytest.approx(2, abs=0.001)
    backend.reset()
    drive(backend, 0, 1, 0)
    for _ in range(250):
        backend.step()
    assert backend.read_joints(backend.joint_ids).position[1] == pytest.approx(2.75, abs=0.06)


def test_invalid_action_is_atomic(backend: PhysicsBackend) -> None:
    with pytest.raises(ValueError, match="nonfinite"):
        drive(backend, 1, float("nan"), 0)
    backend.step()
    assert backend.read_joints(backend.joint_ids).velocity == pytest.approx([0, 0, 0], abs=0.001)


def test_place_and_configured_gravity() -> None:
    backend = DimSimBackend()
    try:
        backend.load(UsdModel.from_file(FIXTURES / "room.usda"), 10_000_000, (0, 0, -1.62))
        backend.place(CRATE, (0, 0, 2, 0, 0, 0, 1))
        backend.step()
        body = backend.read_bodies()[backend.body_ids.index(CRATE)]
        assert body[2] < 2
        assert body[15] == pytest.approx(-1.62, abs=0.001)
    finally:
        backend.close()
