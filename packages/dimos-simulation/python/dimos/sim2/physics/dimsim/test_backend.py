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

from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import compose_usds, scene_revision, sensor_model
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.dimsim.backend import DimSimBackend
from dimos.sim2.physics.interface import PhysicsBackend, capture
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import LAYOUT, DeviceState, JointTargets
from dimos.sim2.state import body_values, entity_id, source_id, wall_time_ns
from dimos.utils.usd_utils.layers import usd_under_namespace

FIXTURES = Path(__file__).with_name("fixtures")
BOT = "dimsim_room/spawns/go2"
CRATE = "dimsim_room/Props/crate"
pytest.importorskip("pxr")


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
    commands = [
        JointCommand(
            joint_id=entity_id(name),
            velocity=value,
            position=math.nan,
            effort=math.nan,
            kp=math.nan,
            kd=math.nan,
        )
        for name, value in zip(backend.joint_ids, values, strict=True)
    ]
    backend.apply_action(commands, [])


def test_geometry_free_imu_tracks_turning_base(room: UsdModel) -> None:
    mount = BOT + "/bot/Geometry/base"
    imu = usd_under_namespace(sensor_model("imu", "sensor").usd, mount)
    scene = compose_usds([(room.usd, None), (imu, mount)])
    backend = DimSimBackend(robots=(BOT,))
    backend.load(scene, 20_000_000)
    try:
        drive(backend, 0.3, 0, 1.0)
        for _ in range(10):
            backend.step()
        rows = body_values(backend.read_bodies())
        base = rows[backend.body_ids.index(mount)]
        sensor = rows[backend.body_ids.index(mount + "/imu/sensor")]
        assert base[12] > 0.5
        assert sensor == pytest.approx(base)
    finally:
        backend.close()


def test_push_hold_and_restore(backend: PhysicsBackend) -> None:
    index = backend.body_ids.index(CRATE)
    initial = body_values(backend.read_bodies())
    assert initial[index, :3] == pytest.approx([1.5, 0, 0.2])
    drive(backend, 1, 0, 0)
    for _ in range(100):
        backend.step()
    state = body_values(backend.read_bodies())
    assert state[index, 0] > 1.6
    assert initial[index, 0] == 1.5
    joints = backend.read_joints(backend.joint_ids)
    assert joints[0].position > 0.6
    assert 0 < joints[0].velocity <= 1.00001
    backend.hold(backend.joint_ids)
    for _ in range(500):
        backend.step()
    assert body_values(backend.read_bodies())[index, 7:13] == pytest.approx(np.zeros(6), abs=1e-3)
    assert [joint.velocity for joint in backend.read_joints(backend.joint_ids)] == pytest.approx(
        [0, 0, 0], abs=0.001
    )
    backend.reset()
    np.testing.assert_array_equal(initial, body_values(backend.read_bodies()))


def test_unwrapped_yaw_and_wall(backend: PhysicsBackend) -> None:
    drive(backend, 0, 0, 2)
    for _ in range(170):
        backend.step()
    joints = backend.read_joints(backend.joint_ids)
    assert joints[2].position > 2 * math.pi
    assert joints[2].velocity == pytest.approx(2, abs=0.001)
    backend.reset()
    drive(backend, 0, 1, 0)
    for _ in range(250):
        backend.step()
    assert backend.read_joints(backend.joint_ids)[1].position == pytest.approx(2.75, abs=0.06)


def test_turning_at_a_wall_keeps_the_box_outside_it(backend: PhysicsBackend) -> None:
    drive(backend, 0, 1, 0)
    for _ in range(160):
        backend.step()
    drive(backend, 0, 0, math.pi / 4)
    for _ in range(50):
        backend.step()
        _, y, yaw = (joint.position for joint in backend.read_joints(backend.joint_ids))
        assert y + 0.2 * (abs(math.cos(yaw)) + abs(math.sin(yaw))) <= 3.0
    assert yaw > 0


def test_invalid_action_is_atomic(backend: PhysicsBackend) -> None:
    with pytest.raises(ValueError, match="nonfinite"):
        drive(backend, 1, float("nan"), 0)
    backend.step()
    assert [joint.velocity for joint in backend.read_joints(backend.joint_ids)] == pytest.approx(
        [0, 0, 0], abs=0.001
    )


def test_first_step_after_placement_sees_the_new_collider(backend: PhysicsBackend) -> None:
    backend.place(CRATE, (0.41, 0, 0.2, 0, 0, 0, 1))
    drive(backend, 1, 0, 0)
    backend.step()
    assert backend.read_joints(backend.joint_ids)[0].position < 0.011


def test_place_and_configured_gravity() -> None:
    backend = DimSimBackend()
    try:
        backend.load(UsdModel.from_file(FIXTURES / "room.usda"), 10_000_000, (0, 0, -1.62))
        backend.place(CRATE, (0, 0, 2, 0, 0, 0, 1))
        backend.step()
        body = body_values(backend.read_bodies())[backend.body_ids.index(CRATE)]
        assert body[2] < 2
        assert body[15] == pytest.approx(-1.62, abs=0.001)
    finally:
        backend.close()


@pytest.mark.parametrize("kind", [DimSimBackend, MujocoBackend])
def test_one_mounted_velocity_command_works_through_both_engines(kind, room: UsdModel) -> None:
    if kind is MujocoBackend:
        pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    robot = SimulatedRobot(BOT, UsdModel.from_file(FIXTURES / "planar_bot.usda"), free=False)
    engine = kind()
    engine.configure_mounts([robot], {})
    try:
        engine.load(room, 2_000_000)
        reader = DeviceState()

        def sample(i: int):
            header = SampleHeader(time_ns=i * 2_000_000, sequence=i, source_id=source_id("sim"))
            packet = capture(engine, header, scene_revision(room))
            reader.apply(WorldState.lcm_decode(packet.lcm_encode()))
            assert reader.ts == wall_time_ns(packet) > 0
            assert {row.key for row in packet.cbor_observations} == {"path", LAYOUT}
            return reader.joints(BOT)

        names, before = sample(0)
        assert names == ["x", "y", "yaw"]
        target = JointTargets(BOT, tuple(names), velocity=(0.5, 0.0, 0.0))
        action = SimActions.lcm_decode(reader.action(target, duration_ns=500_000_000).lcm_encode())
        assert [row.joint_id for row in action.joint_commands] == [
            entity_id(f"{BOT}/{n}") for n in names
        ]
        engine.apply_action(action.joint_commands, action.cbor_commands)
        for _ in range(200):
            engine.step()
        _, moved = sample(200)
        assert moved[0, 0] > before[0, 0] + 0.08
        engine.hold(engine.joint_ids)
        for _ in range(200):
            engine.step()
        _, stopped = sample(400)
        assert np.max(np.abs(stopped[:, 1])) < 0.03
    finally:
        engine.close()


def test_planar_mount_rejects_articulated_and_contact_requirements() -> None:
    model = UsdModel.from_file(FIXTURES / "planar_bot.usda")
    engine = DimSimBackend()
    with pytest.raises(ValueError, match="planar"):
        engine.configure_mounts([SimulatedRobot(BOT, model)], {})
    with pytest.raises(ValueError, match="contact"):
        engine.configure_mounts([SimulatedRobot(BOT, model, free=False)], {"*": 10})
