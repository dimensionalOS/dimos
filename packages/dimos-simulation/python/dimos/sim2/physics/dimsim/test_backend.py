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
import threading

import cbor2
import numpy as np
import psutil
from pydantic import ValidationError
import pytest

from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import compose_usds
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.physics.dimsim.backend import DimSimBackend, DimSimControllerConfig
from dimos.sim2.physics.interface import PhysicsBackend, capture, named_action
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import LAYOUT, DeviceState
from dimos.sim2.state import PATH, entity_paths, hashed_id, joint_names, measured_ns
from dimos.utils.usd_utils.layers import usd_under_namespace

FIXTURES = Path(__file__).with_name("fixtures")
BOT = "dimsim_room/spawns/go2"
CRATE = "dimsim_room/Props/crate"
pytest.importorskip("pxr")


# A sensor that is one rigid frame under its root.
_IMU = """#usda 1.0
(
    defaultPrim = "imu"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "imu"
{
    def Xform "sensor" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
    }
}
"""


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


def test_geometry_free_imu_tracks_turning_base(room: UsdModel) -> None:
    mount = BOT + "/bot/Geometry/base"
    imu = usd_under_namespace(_IMU, mount)
    scene = compose_usds([(room.usd, None), (imu, mount)])
    backend = DimSimBackend(robots=(BOT,))
    backend.load(scene, 20_000_000)
    try:
        drive(backend, 0.3, 0, 1.0)
        for _ in range(10):
            backend.step()
        rows = backend.read_bodies()
        base = rows[backend.body_ids.index(mount)]
        sensor = rows[backend.body_ids.index(mount + "/imu/sensor")]
        assert base[12] > 0.5
        assert sensor == pytest.approx(base)
    finally:
        backend.close()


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


def test_turning_at_a_wall_keeps_the_box_outside_it(backend: PhysicsBackend) -> None:
    drive(backend, 0, 1, 0)
    for _ in range(160):
        backend.step()
    drive(backend, 0, 0, math.pi / 4)
    for _ in range(50):
        backend.step()
        _, y, yaw = backend.read_joints(backend.joint_ids).position
        assert y + 0.2 * (abs(math.cos(yaw)) + abs(math.sin(yaw))) <= 3.0
    assert yaw > 0


def test_invalid_action_is_atomic(backend: PhysicsBackend) -> None:
    with pytest.raises(ValueError, match="nonfinite"):
        drive(backend, 1, float("nan"), 0)
    backend.step()
    assert backend.read_joints(backend.joint_ids).velocity == pytest.approx([0, 0, 0], abs=0.001)


def test_first_step_after_placement_sees_the_new_collider(backend: PhysicsBackend) -> None:
    backend.place(CRATE, (0.41, 0, 0.2, 0, 0, 0, 1))
    drive(backend, 1, 0, 0)
    backend.step()
    assert backend.read_joints(backend.joint_ids).position[0] < 0.011


def test_place_and_the_scenes_gravity() -> None:
    backend = DimSimBackend()
    room = (FIXTURES / "room.usda").read_text()
    moon = room.replace("physics:gravityMagnitude = 9.81", "physics:gravityMagnitude = 1.62")
    try:
        backend.load(UsdModel.from_layer(moon, FIXTURES / "room.usda"), 10_000_000)
        backend.place(CRATE, (0, 0, 2, 0, 0, 0, 1))
        backend.step()
        body = backend.read_bodies()[backend.body_ids.index(CRATE)]
        assert body[2] < 2
        assert body[15] == pytest.approx(-1.62, abs=0.001)
    finally:
        backend.close()


@pytest.mark.parametrize("kind", [DimSimBackend, MujocoBackend])
def test_one_mounted_velocity_command_works_through_both_engines(
    kind, room: UsdModel, request: pytest.FixtureRequest, command
) -> None:
    if kind is MujocoBackend:
        request.getfixturevalue("mujoco_usd")
        engine = MujocoBackend()
        engine.configure_mounts(
            [SimulatedRobot(BOT, UsdModel.from_file(FIXTURES / "planar_bot.usda"))], {}
        )
    else:
        engine = DimSimBackend(robots=(BOT,))
    try:
        engine.load(room, 2_000_000)
        reader = DeviceState()

        def sample(step: int):
            header = SampleHeader(
                time_ns=1_000_000_000 + step * 2_000_000,
                sequence=step,
                source_id=hashed_id("sim"),
            )
            packet = capture(engine, header, hashed_id("fixture"))
            reader.apply(WorldState.lcm_decode(packet.lcm_encode()))
            assert reader.ts == measured_ns(packet) > 0
            assert [row.key for row in packet.cbor_observations if row.key != PATH] == [LAYOUT]
            return packet

        first = sample(0)
        names = tuple(name for name in joint_names(first) if name.startswith(f"{BOT}/"))
        # A mounted robot names its joints by frame; DimSim's configured robot by path under the robot.
        assert [name.rsplit("/", 1)[-1] for name in names] == ["x", "y", "yaw"]
        before = engine.read_joints(names).position
        nan = float("nan")
        target = command(
            first,
            names=names,
            positions=(nan,) * 3,
            velocities=(0.5, 0.0, 0.0),
            kp=nan,
            kd=nan,
            effort=nan,
            ttl=0.5,
        )
        action = SimActions.lcm_decode(target.lcm_encode())
        joint_commands, cbor_commands = named_action(action, entity_paths(first))
        assert joint_commands[0].joint_names == list(names)
        engine.apply_action(joint_commands, cbor_commands)
        for _ in range(200):
            engine.step()
        sample(200)
        assert engine.read_joints(names).position[0] > before[0] + 0.08
        engine.hold(engine.joint_ids)
        for _ in range(200):
            engine.step()
        sample(400)
        assert np.max(np.abs(engine.read_joints(names).velocity)) < 0.03
    finally:
        engine.close()


BOT_B = "dimsim_room/spawns/go2b"
SECOND_SPAWN = """    def Scope "spawns"
    {
        def Xform "go2b" (
            prepend apiSchemas = ["DimosSpawnAPI"]
        )
        {
            double3 xformOp:translate = (0, 1, 0.35)
            uniform token[] xformOpOrder = ["xformOp:translate"]

            def Cube "volume"
            {
                uniform token purpose = "guide"
                double size = 0.6
            }
        }
"""


def room_text(props: str = "", geometry: str = "", spawns: str = "") -> str:
    text = (FIXTURES / "room.usda").read_text()
    text = text.replace('def Scope "Props"\n    {\n', 'def Scope "Props"\n    {\n' + props)
    text = text.replace(
        'def Scope "Geometry"\n    {\n', 'def Scope "Geometry"\n    {\n' + geometry, 1
    )
    return text.replace(
        '    def Scope "spawns"\n    {\n', spawns or '    def Scope "spawns"\n    {\n'
    )


def loaded(
    room_usd: str, bot: str | None = None, robots: tuple[str, ...] = (BOT,)
) -> DimSimBackend:
    parts = [
        (usd_under_namespace(bot or (FIXTURES / "planar_bot.usda").read_text(), r), r)
        for r in robots
    ]
    backend = DimSimBackend(robots=robots)
    backend.load(compose_usds([*parts, (room_usd, None)]), 20_000_000)
    return backend


def layout_of(backend: DimSimBackend) -> list[list]:
    (row,) = [row for row in backend.read_cbor_observations(0) if row.key == LAYOUT]
    assert row.entity_id == "world"
    return cbor2.loads(row.value)


def test_layout_lists_free_props_by_short_name_without_robots() -> None:
    backend = DimSimBackend()
    backend.load(UsdModel.from_file(FIXTURES / "room.usda"), 20_000_000)
    try:
        assert layout_of(backend) == [["crate", backend.body_ids.index(CRATE), [], False]]
    finally:
        backend.close()


def loaded_with_worker() -> tuple[DimSimBackend, psutil.Process]:
    """A loaded room, with the worker process its load started."""
    before = {child.pid for child in psutil.Process().children()}
    backend = DimSimBackend()
    backend.load(UsdModel.from_file(FIXTURES / "room.usda"), 20_000_000)
    (worker,) = [child for child in psutil.Process().children() if child.pid not in before]
    return backend, worker


def test_interrupt_unblocks_a_call_waiting_on_a_stalled_worker() -> None:
    backend, worker = loaded_with_worker()
    # A stopped worker reads requests and never replies.
    worker.suspend()
    failures: list[BaseException] = []

    def call() -> None:
        try:
            backend.step()
        except BaseException as error:
            failures.append(error)

    caller = threading.Thread(target=call)
    caller.start()
    backend.interrupt()
    caller.join()
    backend.close()
    assert len(failures) == 1 and isinstance(failures[0], RuntimeError)


def test_close_after_a_request_to_a_dead_worker_does_not_raise() -> None:
    backend, worker = loaded_with_worker()
    worker.kill()
    worker.wait()
    # The request stays buffered, as the worker is gone before it is flushed.
    with pytest.raises(RuntimeError, match="DimSim exited"):
        backend.step()
    backend.close()


def test_a_reply_larger_than_a_pipe_buffer_arrives_whole() -> None:
    props = "".join(
        f'def Cube "c{index}" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI"])\n'
        f"{{\n double size = 0.1\n double3 xformOp:translate = ({index % 50 * 0.1 - 2.5}, {index // 50 * 0.1 - 2.5}, 1)\n"
        f' uniform token[] xformOpOrder = ["xformOp:translate"]\n}}\n'
        for index in range(2000)
    )
    backend = DimSimBackend()
    backend.load(UsdModel.from_layer(room_text(props=props)), 20_000_000)
    try:
        backend.step()
        assert len(backend.root_ids) == 2001
    finally:
        backend.close()


def test_visual_only_geometry_does_not_block_a_robot() -> None:
    decor = """        def Cube "decor"
        {
            double size = 1
            double3 xformOp:translate = (0, 1, 0.5)
            float3 xformOp:scale = (2, 0.2, 1)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
        }
"""
    backend = loaded(room_text(geometry=decor))
    try:
        drive(backend, 0, 1, 0)
        for _ in range(100):
            backend.step()
        assert backend.read_joints(backend.joint_ids).position[1] > 1.5
    finally:
        backend.close()


@pytest.mark.parametrize(
    ("joint", "free"),
    [
        ("rel physics:body1 = </dimsim_room/Props/crate>", False),
        ("rel physics:body0 = </dimsim_room/Props/crate>", False),
        ("rel physics:body1 = </dimsim_room/Props/crate>\nbool physics:jointEnabled = 0", True),
    ],
)
def test_fixed_joints_hold_props_to_the_world_from_either_end_when_enabled(
    joint: str, free: bool
) -> None:
    backend = DimSimBackend()
    backend.load(
        UsdModel.from_layer(room_text(props=f'def PhysicsFixedJoint "pin"\n{{\n{joint}\n}}\n')),
        20_000_000,
    )
    try:
        assert (CRATE in backend.root_ids) is free
    finally:
        backend.close()


def test_a_disabled_rigid_body_stays_static() -> None:
    text = room_text().replace(
        "float physics:mass = 2",
        "float physics:mass = 2\n            bool physics:rigidBodyEnabled = 0",
    )
    backend = DimSimBackend()
    backend.load(UsdModel.from_layer(text), 20_000_000)
    try:
        assert CRATE not in backend.root_ids
    finally:
        backend.close()


def test_slides_whose_axis_is_turned_by_their_joint_frame_drive_along_x_and_y() -> None:
    bot = (FIXTURES / "planar_bot.usda").read_text()
    # Z turned onto X (about Y) and onto Y (about X): the same robot written the way pushers.usda writes it.
    bot = bot.replace(
        'uniform token physics:axis = "X"',
        'uniform token physics:axis = "Z"\n                quatf physics:localRot0 = (0.70710677, 0, 0.70710677, 0)\n'
        "                quatf physics:localRot1 = (0.70710677, 0, 0.70710677, 0)",
    ).replace(
        'uniform token physics:axis = "Y"',
        'uniform token physics:axis = "Z"\n                quatf physics:localRot0 = (0.70710677, -0.70710677, 0, 0)\n'
        "                quatf physics:localRot1 = (0.70710677, -0.70710677, 0, 0)",
    )
    backend = loaded(room_text(), bot)
    try:
        drive(backend, 0.5, -0.5, 0)
        for _ in range(50):
            backend.step()
        x, y, _ = backend.read_joints(backend.joint_ids).position
        base = backend.read_bodies()[backend.body_ids.index(BOT + "/bot/Geometry/base")]
        assert x == pytest.approx(0.5, abs=0.02) and y == pytest.approx(-0.5, abs=0.02)
        assert base[:2] == pytest.approx([0.5, -0.5], abs=0.02)
    finally:
        backend.close()


@pytest.mark.parametrize(
    ("extra", "match"),
    [
        (
            '            def PhysicsRevoluteJoint "arm"\n            {\n                uniform token physics:axis = "X"\n'
            "                rel physics:body0 = </bot/Geometry/base>\n            }\n",
            "x/y",
        ),
        (
            '            def PhysicsRevoluteJoint "spin"\n            {\n                uniform token physics:axis = "Z"\n'
            "                rel physics:body0 = </bot/Geometry/base>\n            }\n",
            "repeated",
        ),
        ("                float physics:upperLimit = 0.5\n", "travel limits"),
    ],
)
def test_robots_dimsim_cannot_move_faithfully_are_refused(extra: str, match: str) -> None:
    bot = (FIXTURES / "planar_bot.usda").read_text()
    if "Limit" in extra:
        bot = bot.replace(
            'uniform token physics:axis = "X"\n', 'uniform token physics:axis = "X"\n' + extra
        )
    else:
        bot = bot.replace(
            '            def PhysicsRevoluteJoint "yaw"',
            extra + '            def PhysicsRevoluteJoint "yaw"',
        )
    with pytest.raises(ValueError, match=match):
        loaded(room_text(), bot).close()


def test_a_turned_plane_is_a_wall_at_its_surface() -> None:
    # A plane turned to face -y at y = 1: its slab must lie behind it, not straddle it.
    wall = """        def Plane "wall" (
            prepend apiSchemas = ["PhysicsCollisionAPI"]
        )
        {
            uniform token axis = "Z"
            double width = 4
            double length = 4
            double3 xformOp:translate = (0, 1, 0.5)
            float3 xformOp:rotateXYZ = (90, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
        }
"""
    backend = loaded(room_text(geometry=wall))
    try:
        drive(backend, 0, 1, 0)
        for _ in range(100):
            backend.step()
        assert backend.read_joints(backend.joint_ids).position[1] == pytest.approx(0.75, abs=0.06)
    finally:
        backend.close()


def test_robots_driving_into_each_other_never_overlap() -> None:
    backend = loaded(room_text(spawns=SECOND_SPAWN), robots=(BOT, BOT_B))
    try:
        command = JointCommand(
            joint_names_length=6,
            joint_names=list(backend.joint_ids),
            interface_name="velocity",
            values_length=6,
            values=[0, 5, 0, 0, -5, 0],
        )
        backend.apply_action([command], [])
        bases = [backend.body_ids.index(f"{robot}/bot/Geometry/base") for robot in (BOT, BOT_B)]
        for _ in range(20):
            backend.step()
            rows = backend.read_bodies()
            assert rows[bases[1], 1] - rows[bases[0], 1] >= 0.4 - 1e-3
    finally:
        backend.close()


def test_a_robot_fast_enough_to_jump_another_in_one_step_still_stops_at_it() -> None:
    backend = loaded(room_text(spawns=SECOND_SPAWN), robots=(BOT, BOT_B))
    try:
        command = JointCommand(
            joint_names_length=6,
            joint_names=list(backend.joint_ids),
            interface_name="velocity",
            values_length=6,
            # 2 m in one 20 ms step: its destination is clear, past the other robot 1 m ahead.
            values=[0, 100, 0, 0, 0, 0],
        )
        backend.apply_action([command], [])
        bases = [backend.body_ids.index(f"{robot}/bot/Geometry/base") for robot in (BOT, BOT_B)]
        backend.step()
        rows = backend.read_bodies()
        assert rows[bases[1], 1] - rows[bases[0], 1] >= 0.4 - 1e-3
    finally:
        backend.close()


def test_a_robot_blocked_by_another_slides_along_it() -> None:
    backend = loaded(room_text(spawns=SECOND_SPAWN), robots=(BOT, BOT_B))
    try:
        command = JointCommand(
            joint_names_length=6,
            joint_names=list(backend.joint_ids),
            interface_name="velocity",
            values_length=6,
            values=[-1, 5, 0, 0, 0, 0],
        )
        backend.apply_action([command], [])
        bases = [backend.body_ids.index(f"{robot}/bot/Geometry/base") for robot in (BOT, BOT_B)]
        start = backend.read_bodies()[bases[0], 0]
        for _ in range(5):
            backend.step()
        rows = backend.read_bodies()
        # Blocked in y by the other robot, it still moved in x.
        assert rows[bases[1], 1] - rows[bases[0], 1] >= 0.4 - 1e-3
        assert rows[bases[0], 0] == pytest.approx(start - 5 * 0.02, abs=1e-3)
    finally:
        backend.close()


def test_the_layout_indexes_the_joints_that_were_read() -> None:
    backend = loaded(room_text(spawns=SECOND_SPAWN), robots=(BOT, BOT_B))
    try:
        second = tuple(joint for joint in backend.joint_ids if joint.startswith(BOT_B + "/"))
        backend.read_joints(second)
        robots = {name: joints for name, _, joints, robot in layout_of(backend) if robot}
        assert robots == {BOT: [], BOT_B: [0, 1, 2]}
    finally:
        backend.close()


def test_a_turn_check_of_zero_is_refused() -> None:
    with pytest.raises(ValidationError):
        DimSimControllerConfig(turn_check_deg=0)


def test_a_stage_not_in_meters_is_refused() -> None:
    text = room_text().replace("metersPerUnit = 1", "metersPerUnit = 0.01")
    with pytest.raises(ValueError, match="meters"):
        DimSimBackend().load(UsdModel.from_layer(text), 20_000_000)
