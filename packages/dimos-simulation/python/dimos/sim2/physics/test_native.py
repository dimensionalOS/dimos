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

from collections.abc import Callable, Iterator
from contextlib import closing
from math import nan
from typing import Any

import cbor2
import pytest

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.robot.assets.model import UsdModel
from dimos.sim2.contacts import CONTACT_STATE
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.interface import PhysicsBackend, capture
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets, interfaces
from dimos.sim2.state import entity_id
from dimos.sim2.utils.devices import SimulatedRobot
from dimos.utils.testing.waiting import wait_until

pytestmark = pytest.mark.native_e2e

BackendPair = tuple[PhysicsBackend, PhysicsBackend]
DT_NS = 2_000_000
NECK = "dog/neck"
CRATE = "scene/Geometry/crate"


@pytest.fixture
def pair() -> Iterator[BackendPair]:
    from dimos.sim2.mujoco.test_backend import TOY, _composed, _scene, _spot, _with_a_driven_neck
    from dimos.sim2.physics.native import NativeMujocoBackend

    robot = UsdModel.from_layer(_with_a_driven_neck(TOY.read_text(), 0.01, 0.001, 0.2))
    room = _scene(dog=_spot(0.0, 0.0, 1.0), cat=_spot(0.0, 2.0, 1.0))
    scene = _composed(room, {"dog": robot, "cat": robot})
    devices = [
        SimulatedRobot("dog", robot, held_until_commanded=True, contact_rate_hz=50),
        SimulatedRobot("cat", robot),
    ]
    with closing(MujocoBackend()) as python, closing(NativeMujocoBackend()) as native:
        for backend in (python, native):
            backend.configure_mounts(devices, {"crate": 25})
            backend.load(scene, DT_NS)
        yield python, native


def _target() -> list[JointCommand]:
    law = JointTargets("dog", ("neck",), position=(0.5,), kp=(0.05,), kd=(0.005,))
    return interfaces(law, [entity_id(NECK)])


def _sample(
    backend: PhysicsBackend, tick: int
) -> tuple[list[bytes], list[bytes], dict[tuple[int, str], Any]]:
    props = backend.read_cbor_observations(1_000_000_000 + tick * DT_NS)
    return (
        [row.lcm_encode() for row in backend.read_bodies()],
        [row.lcm_encode() for row in backend.read_joints((NECK, "cat/neck"))],
        {(row.entity_id, row.key): cbor2.loads(row.value) for row in props},
    )


def test_rejected_batch_neither_applies_first_target_nor_releases_the_base(
    pair: BackendPair,
) -> None:
    python, native = pair
    before = _sample(python, 0)
    assert _sample(native, 0) == before
    target = _target()
    with pytest.raises(ValueError, match="duplicate joint target"):
        native.apply_action(target + target, [])
    for backend in pair:
        backend.step()
    assert _sample(native, 1) == before

    # Release both bases under identical commands. A partial write now changes motion.
    for backend in pair:
        backend.apply_action(target, [])
    replacement = interfaces(JointTargets("dog", ("neck",), position=(0.0,)), [entity_id(NECK)])
    with pytest.raises(ValueError, match="unsupported CBOR command"):
        native.apply_action(
            replacement, [CborCommand(entity_id=0, key="x", value=b"\x01", value_length=1)]
        )
    for backend in pair:
        backend.step()
    assert _sample(native, 2) == _sample(python, 2)


def test_native_matches_mounted_drives_contacts_and_reset(pair: BackendPair) -> None:
    python, native = pair
    assert native.body_ids == python.body_ids
    assert native.joint_ids == python.joint_ids
    assert native.driven_joint_ids == python.driven_joint_ids
    assert native.root_ids == python.root_ids
    initial = _sample(python, 0)
    assert _sample(native, 0) == initial
    snapshot = capture(native, 1, 1, acquired_at_wall_ns=1_000_000_000)
    wire = snapshot.lcm_encode()
    for backend in pair:
        backend.apply_action(_target(), [])
    for tick in range(1, 301):
        for backend in pair:
            backend.step()
        assert _sample(native, tick) == _sample(python, tick)
    _, _, props = _sample(native, 300)
    crate = props[entity_id(CRATE), CONTACT_STATE]
    assert sum(c["normal_force_n"] for c in crate["contacts"]) > 0
    assert snapshot.lcm_encode() == wire
    for backend in pair:
        backend.hold((NECK,))
        backend.step()
    assert _sample(native, 301) == _sample(python, 301)
    native.reset()
    native.step()
    assert _sample(native, 0) == initial


def test_place_repositions_a_moving_free_body_and_clears_its_velocity(pair: BackendPair) -> None:
    python, native = pair
    pose = (0.25, 0.0, 2.0, 0.0, 0.0, 2.0, 0.0)
    for backend in pair:
        backend.apply_action(_target(), [])
        backend.step()
        backend.place(CRATE, pose)
    placed = _sample(python, 1)
    assert _sample(native, 1) == placed
    with pytest.raises(ValueError, match="free root"):
        native.place(NECK, pose)
    assert _sample(native, 1) == placed


def test_native_worker_applies_and_expires_a_target(
    make_sim: Callable[..., SimModule], command: Callable[..., SimActions]
) -> None:
    from dimos.sim2.physics.native import NativeMujocoBackend

    axis = "world/world/left_mount/cartesian_pusher/joints/slide_x"
    sim = make_sim(backend_type=NativeMujocoBackend, joint_ids=(axis,))
    sim.submit(command(sim.inspect(), positions=(0.3,), ttl=0.5))
    wait_until(lambda: sim.status()["expired_targets"] == 1, timeout=3)
    assert sim.status()["accepted_commands"] == 1
    assert sim.inspect().joints[0].position > 0.1


def test_mixed_servo_and_effort_preserve_joint_order_and_restore_gains(
    backend: MujocoBackend, world: UsdModel, motor_commands: Callable[..., list[JointCommand]]
) -> None:
    from dimos.sim2.physics.native import NativeMujocoBackend

    with closing(NativeMujocoBackend()) as native:
        native.load(world, DT_NS)
        axes = tuple(j for j in backend.driven_joint_ids if j.endswith("/slide_x"))
        for order in (axes, axes[::-1]):
            rows = motor_commands(
                names=order, positions=(0.1, nan), velocity=nan, kp=nan, kd=nan, effort=nan
            )
            rows[1].effort = 1.5
            for engine in (backend, native):
                engine.apply_action(rows, [])
                engine.step()
            assert [j.lcm_encode() for j in native.read_joints(order)] == [
                j.lcm_encode() for j in backend.read_joints(order)
            ]
