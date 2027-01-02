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

from contextlib import closing

import numpy as np
import pytest

from dimos.msgs.raw.world_msgs.CborCommand import CborCommand
from dimos.robot.assets.model import UsdModel
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.physics.backend.mujoco.drives import usd_with_drives
from dimos.sim2.utils.poses import poses_by_id
from dimos.utils.usd_utils.pxr import frame_path, layer_from, load_pxr


def test_targets_push_box_and_do_not_move_other_robot(backend, poses, motor_commands):
    backend.apply_action(motor_commands(positions=(0.65,)), [])
    for _ in range(1000):
        backend.step()
    joints = backend.read_joints(
        (
            "world/world/left_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
        )
    )
    assert [joint.position for joint in joints] == pytest.approx([0.65, 0], abs=0.001)
    assert poses_by_id(poses())["world/world/box_mount/box/box"].position.x > 0.15


def test_unsupported_cbor_rejects_whole_action_before_joint_mutation(backend, motor_commands):
    before = backend.data.ctrl.copy()
    with pytest.raises(ValueError, match="unsupported CBOR command"):
        backend.apply_action(
            motor_commands(positions=(0.5,)),
            [
                CborCommand(
                    entity_id=0,
                    key="unknown",
                    value_length=1,
                    value=b"\x01",
                )
            ],
        )
    np.testing.assert_array_equal(backend.data.ctrl, before)
    for _ in range(100):
        backend.step()
    assert backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))[
        0
    ].position == pytest.approx(0)


def test_invalid_target_batch_is_atomic(backend, motor_commands):
    with pytest.raises(ValueError, match="not a driven joint"):
        backend.apply_action(
            motor_commands(
                names=(
                    "world/world/left_mount/cartesian_pusher/joints/slide_x",
                    "world/world/door_mount/door/joints/hinge",
                ),
                positions=(0.5, 0.5),
            ),
            [],
        )
    for _ in range(100):
        backend.step()
    assert backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))[
        0
    ].position == pytest.approx(0)


@pytest.mark.parametrize("side,direction", [(0, -1), (1, 1)])
def test_joint_limit_roundoff_is_clamped_but_out_of_range_is_rejected(
    backend, motor_commands, side, direction
):
    limit = backend.model.joint("world/world/left_mount/cartesian_pusher/joints/slide_x").range[
        side
    ]
    backend.apply_action(motor_commands(positions=(limit + direction * 3e-12,), kp=100), [])
    aid = backend.model.actuator("world/world/left_mount/cartesian_pusher/joints/slide_x").id
    assert backend.data.ctrl[aid] == 100 * limit
    before = backend.data.ctrl.copy()

    with pytest.raises(ValueError, match="target outside joint limits"):
        backend.apply_action(motor_commands(positions=(limit + direction * 1e-6,)), [])
    np.testing.assert_array_equal(backend.data.ctrl, before)


def test_compiling_usd_drives_preserves_authored_servo_limits(mujoco_usd, world, motor_commands):
    usd = world.usd.replace(
        'uniform token mjc:biasType = "affine"',
        """uniform token mjc:biasType = "affine"
        uniform token mjc:ctrlLimited = "true"
        uniform double mjc:ctrlRange:min = -0.5
        uniform double mjc:ctrlRange:max = 0.5""",
    )
    with closing(MujocoBackend(UsdModel.from_layer(usd))) as backend:
        target = motor_commands(
            positions=(0.6,), velocity=np.nan, kp=np.nan, kd=np.nan, effort=np.nan
        )
        with pytest.raises(ValueError, match="target outside actuator limits"):
            backend.apply_action(target, [])
        backend.apply_action(motor_commands(positions=(0.2,), kp=40), [])
        backend.step()
        (joint,) = backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))
        assert joint.effort == pytest.approx(40 * (0.2 - joint.position) - 20 * joint.velocity)


def test_motor_law_applies_velocity_gains_and_feedforward_each_step(backend, motor_commands):
    backend.apply_action(
        motor_commands(velocity=0.2, kp=40, kd=3, effort=1.5),
        [],
    )
    backend.step()
    (joint,) = backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    assert joint.effort == pytest.approx(
        40 * (0.2 - joint.position) + 3 * (0.2 - joint.velocity) + 1.5
    )


def test_mixed_position_and_effort_commands_restore_authored_gains_per_joint(
    backend, motor_commands
):
    names = (
        "world/world/left_mount/cartesian_pusher/joints/slide_x",
        "world/world/right_mount/cartesian_pusher/joints/slide_x",
    )
    for order in (names, names[::-1]):
        rows = motor_commands(
            names=order,
            positions=(0.1, np.nan),
            velocity=np.nan,
            kp=np.nan,
            kd=np.nan,
            effort=np.nan,
        )
        rows[1].effort = 1.5
        backend.apply_action(rows, [])
        backend.step()
        servo, motor = backend.read_joints(order)
        assert servo.effort == pytest.approx(200 * (0.1 - servo.position) - 20 * servo.velocity)
        assert motor.effort == pytest.approx(1.5)


def test_sample_is_owned_and_complete(backend, poses, motor_commands):
    sample = poses()
    before = sample.lcm_encode()
    backend.apply_action(motor_commands(positions=(0.2,)), [])
    for _ in range(100):
        backend.step()
    assert sample.lcm_encode() == before
    assert set(poses_by_id(sample)) == set(backend.body_ids)


@pytest.mark.parametrize("field,value", [("kp", -1), ("kd", -1), ("effort", float("inf"))])
def test_bad_motor_batch_leaves_actuator_unchanged(backend, motor_commands, field, value):
    targets = motor_commands()
    setattr(targets[0], field, value)
    before = backend.data.ctrl.copy()
    with pytest.raises(ValueError, match="finite with nonnegative gains"):
        backend.apply_action(targets, [])
    np.testing.assert_array_equal(backend.data.ctrl, before)


def test_nan_omits_damping_and_feedforward_terms(backend, motor_commands):
    (target,) = motor_commands(kp=40, kd=np.nan, velocity=np.nan, effort=np.nan)
    backend.apply_action([target], [])
    backend.step()
    (joint,) = backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    assert joint.effort == pytest.approx(40 * (0.2 - joint.position))


@pytest.mark.parametrize("damage", ["duplicate", "unknown", "missing_position"])
def test_malformed_joint_commands_reject_entire_action(backend, motor_commands, damage):
    rows = motor_commands()
    if damage == "duplicate":
        rows.append(rows[0])
    elif damage == "unknown":
        rows[0].joint_id = 0
    else:
        rows[0].position = np.nan
    ctrl, gain, bias = (
        backend.data.ctrl.copy(),
        backend.model.actuator_gainprm.copy(),
        backend.model.actuator_biasprm.copy(),
    )
    with pytest.raises(ValueError):
        backend.apply_action(rows, [])
    np.testing.assert_array_equal(backend.data.ctrl, ctrl)
    np.testing.assert_array_equal(backend.model.actuator_gainprm, gain)
    np.testing.assert_array_equal(backend.model.actuator_biasprm, bias)


def test_joint_ids_route_targets_even_when_commands_are_reordered(backend, motor_commands):
    rows = motor_commands(
        names=(
            "world/world/left_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
        ),
        positions=(0.2, 0.1),
    )
    backend.apply_action(list(reversed(rows)), [])
    for _ in range(500):
        backend.step()
    joints = backend.read_joints(
        (
            "world/world/left_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
        )
    )
    assert [joint.position for joint in joints] == pytest.approx([0.2, 0.1], abs=0.001)


@pytest.mark.parametrize(
    "joint_id,kind,usd_target",
    [
        ("world/world/left_mount/cartesian_pusher/joints/slide_x", "linear", 0.25),
        ("world/world/door_mount/door/joints/hinge", "angular", np.degrees(0.25)),
    ],
)
def test_authored_drive_target_reaches_native_joint_in_si_units(
    backend, world, joint_id, kind, usd_target
):
    usd = usd_with_drives(world.usd, {joint_id: (40, 2, 0.25)})
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "drive test", None))
    joint = next(p for p in stage.Traverse() if frame_path(p) == joint_id)
    assert pxr.UsdPhysics.DriveAPI(joint, kind).GetTargetPositionAttr().Get() == pytest.approx(
        usd_target
    )

    scene = UsdModel.from_layer(usd)
    backend.close()
    backend.load(scene, 2_000_000)
    with closing(MujocoBackend()) as observed, closing(MujocoBackend(scene)) as offline:
        observed.configure_mounts([], {"*": 25})
        observed.load(scene, 2_000_000)
        for engine in (backend, observed, offline):
            assert engine.read_joints((joint_id,))[0].position == pytest.approx(0.25)
