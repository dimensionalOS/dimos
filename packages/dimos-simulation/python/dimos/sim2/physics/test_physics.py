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

import numpy as np
import pytest

from dimos.robot.assets.model import UsdModel
from dimos.sim2._sim2_test_helpers import device_entity
from dimos.sim2.cbor import NamedCbor
from dimos.sim2.physics.mujoco import MujocoBackend, usd_without_static_looks
from dimos.sim2.projection import DeviceState
from dimos.sim2.state import POSITION, body_names, body_rows
from dimos.utils.usd_utils.frames import usd_with_frame_names
from dimos.utils.usd_utils.pxr import frame_path, layer_from, load_pxr


def usd_with_drive(
    usd: str,
    joint_id: str,
    kp: float,
    kd: float,
    target: float,
    target_velocity: float = 0.0,
    max_force: float | None = None,
) -> str:
    """``usd`` with a UsdPhysics drive on ``joint_id`` (target in meters or radians), as an asset author writes it."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "drive test", None)
    stage = pxr.Usd.Stage.Open(layer)
    joint = next(p for p in stage.Traverse() if frame_path(p) == joint_id)
    linear = joint.IsA(pxr.UsdPhysics.PrismaticJoint)
    drive = pxr.UsdPhysics.DriveAPI.Apply(joint, "linear" if linear else "angular")
    drive.CreateStiffnessAttr(kp)
    drive.CreateDampingAttr(kd)
    drive.CreateTargetPositionAttr(target if linear else float(np.degrees(target)))
    drive.CreateTargetVelocityAttr(target_velocity)
    if max_force is not None:
        drive.CreateMaxForceAttr(max_force)
    return str(layer.ExportToString())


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
    assert joints.position == pytest.approx([0.65, 0], abs=0.001)
    state = poses()
    assert (
        body_rows(state)[body_names(state).index("world/world/box_mount/box/box"), POSITION][0]
        > 0.15
    )


def test_unsupported_cbor_rejects_whole_action_before_joint_mutation(backend, motor_commands):
    before = backend.data.ctrl.copy()
    with pytest.raises(ValueError, match="unsupported CBOR command"):
        backend.apply_action(
            motor_commands(positions=(0.5,)),
            [NamedCbor("world", "unknown", b"\x01")],
        )
    np.testing.assert_array_equal(backend.data.ctrl, before)
    for _ in range(100):
        backend.step()
    assert backend.read_joints(
        ("world/world/left_mount/cartesian_pusher/joints/slide_x",)
    ).position == pytest.approx([0])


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
    assert backend.read_joints(
        ("world/world/left_mount/cartesian_pusher/joints/slide_x",)
    ).position == pytest.approx([0])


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


def test_motor_law_applies_velocity_gains_and_feedforward_each_step(backend, motor_commands):
    backend.apply_action(
        motor_commands(velocity=0.2, kp=40, kd=3, effort=1.5),
        [],
    )
    backend.step()
    joints = backend.read_joints(("world/world/left_mount/cartesian_pusher/joints/slide_x",))
    assert joints.effort[0] == pytest.approx(
        40 * (0.2 - joints.position[0]) + 3 * (0.2 - joints.velocity[0]) + 1.5
    )


def test_sample_is_owned_and_complete(backend, poses, motor_commands):
    sample = poses()
    before = sample.lcm_encode()
    backend.apply_action(motor_commands(positions=(0.2,)), [])
    for _ in range(100):
        backend.step()
    assert sample.lcm_encode() == before
    assert body_names(sample) == list(backend.body_ids)


@pytest.mark.parametrize(
    "field,value", [("kp", -1), ("kd", float("nan")), ("effort", float("inf"))]
)
def test_bad_motor_batch_leaves_actuator_unchanged(backend, motor_commands, field, value):
    targets = motor_commands()
    next(row for row in targets if row.interface_name == field).values[0] = value
    before = backend.data.ctrl.copy()
    with pytest.raises(ValueError, match="finite with nonnegative gains"):
        backend.apply_action(targets, [])
    np.testing.assert_array_equal(backend.data.ctrl, before)


@pytest.mark.parametrize(
    "damage", ["missing", "duplicate", "unknown", "count", "values", "names", "different_joints"]
)
def test_malformed_interfaces_reject_entire_action(backend, motor_commands, damage):
    rows = motor_commands()
    if damage == "missing":
        rows.pop()
    elif damage == "duplicate":
        rows.append(rows[0])
    elif damage == "unknown":
        rows[0].interface_name = "stiffness_typo"
    elif damage == "count":
        rows[0].values_length = 2
    elif damage == "values":
        rows[0].values = []
        rows[0].values_length = 0
    elif damage == "names":
        rows[0].joint_names = [""]
    else:
        rows[1].joint_names = ["world/world/right_mount/cartesian_pusher/joints/slide_x"]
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


def test_interfaces_resolve_names_even_when_rows_are_reordered(backend, motor_commands):
    rows = motor_commands(
        names=(
            "world/world/left_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
        ),
        positions=(0.2, 0.1),
    )
    rows[0].joint_names.reverse()
    rows[0].values.reverse()
    backend.apply_action(list(reversed(rows)), [])
    for _ in range(500):
        backend.step()
    assert backend.read_joints(
        (
            "world/world/left_mount/cartesian_pusher/joints/slide_x",
            "world/world/right_mount/cartesian_pusher/joints/slide_x",
        )
    ).position == pytest.approx([0.2, 0.1], abs=0.001)


@pytest.mark.parametrize(
    "joint_id,kind,usd_target",
    [
        ("world/world/left_mount/cartesian_pusher/joints/slide_x", "linear", 0.25),
        ("world/world/door_mount/door/joints/hinge", "angular", np.degrees(0.25)),
    ],
)
def test_authored_drive_target_reaches_native_joint_in_si_units(
    backend, world, motor_commands, joint_id, kind, usd_target
):
    usd = usd_with_drive(world.usd, joint_id, 40, 2, 0.25)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "drive test", None))
    joint = next(p for p in stage.Traverse() if frame_path(p) == joint_id)
    assert pxr.UsdPhysics.DriveAPI(joint, kind).GetTargetPositionAttr().Get() == pytest.approx(
        usd_target
    )

    backend.close()
    backend.load(UsdModel.from_layer(usd), 2_000_000)
    assert backend.read_joints((joint_id,)).position == pytest.approx([0.25])
    # The authored drive is a servo that takes targets, even on a joint with no MuJoCo actuator.
    backend.apply_action(motor_commands(names=(joint_id,), positions=(0.1,)), [])
    for _ in range(2000):
        backend.step()
    assert backend.read_joints((joint_id,)).position == pytest.approx([0.1], abs=0.005)


def test_a_velocity_drive_starts_at_its_authored_velocity(backend, world):
    slide = "world/world/left_mount/cartesian_pusher/joints/slide_x"
    backend.close()
    backend.load(UsdModel.from_layer(usd_with_drive(world.usd, slide, 0, 5, 0, 0.1)), 2_000_000)
    assert backend.data.ctrl[backend.model.actuator(slide).id] == pytest.approx(0.1)
    # The first sample's effort already drives toward that velocity (damping 5 times 0.1 m/s), before any step.
    assert backend.read_joints((slide,)).effort == pytest.approx([0.5])


def test_a_ball_joint_is_a_body_pose_not_a_scalar_joint(mujoco_usd, world):
    usd = world.usd.replace('def PhysicsRevoluteJoint "hinge"', 'def PhysicsSphericalJoint "hinge"')
    backend = MujocoBackend()
    backend.load(UsdModel.from_layer(usd, world.source_path), 2_000_000)
    try:
        assert "world/world/door_mount/door/joints/hinge" not in backend.joint_ids
        assert backend.read_joints(backend.joint_ids).name == list(backend.joint_ids)
    finally:
        backend.close()


def test_a_geared_drive_still_rests_at_its_joint_target(backend, motor_commands):
    slide = "world/world/left_mount/cartesian_pusher/joints/slide_x"
    aid = backend.model.actuator(slide).id
    backend.model.actuator_gear[aid, 0] = 2.0
    backend.apply_action(motor_commands(positions=(0.2,)), [])
    for _ in range(1000):
        backend.step()
    assert backend.read_joints((slide,)).position == pytest.approx([0.2], abs=0.001)


def test_a_drive_on_a_joint_with_a_frame_name_starts_at_its_target(mujoco_usd, world):
    joint = "world/world/door_mount/door/joints/hinge"
    usd = usd_with_drive(world.usd, joint, 40, 2, 0.25)
    usd = usd_with_frame_names(usd, "", {joint: "door_hinge"})
    backend = MujocoBackend()
    backend.load(UsdModel.from_layer(usd, world.source_path), 2_000_000)
    try:
        assert backend.read_joints(("door_hinge",)).position == pytest.approx([0.25])
    finally:
        backend.close()


def test_a_world_without_robots_still_lists_its_free_objects(poses):
    world = DeviceState()
    world.apply(poses())
    assert device_entity(world, "box") is not None


def test_physics_leaves_out_only_the_looks_of_what_never_moves():
    usd = """#usda 1.0
(
    defaultPrim = "w"
)
def Xform "w"
{
    def Mesh "look"
    {
    }
    def Cube "shell" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
        bool physics:collisionEnabled = 0
    }
    def Cube "wall" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
    }
    def Xform "box" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI"]
    )
    {
        def Cube "paint"
        {
        }
    }
}
"""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd_without_static_looks(usd), "a scene", None))
    active = {str(p.GetPath()) for p in stage.Traverse()}
    assert active == {"/w", "/w/wall", "/w/box", "/w/box/paint"}


def test_measuring_contacts_keeps_the_scenes_starting_pose(mujoco_usd, world):
    hinge = "world/world/door_mount/door/joints/hinge"
    backend = MujocoBackend()
    backend.configure_mounts([], {"*": 50})
    backend.load(
        UsdModel.from_layer(usd_with_drive(world.usd, hinge, 40, 2, 0.25), world.source_path),
        2_000_000,
    )
    try:
        (compiled,) = [name for name in backend.joint_ids if name.endswith("hinge")]
        assert backend.read_joints((compiled,)).position == pytest.approx([0.25])
    finally:
        backend.close()


def test_a_drive_allowed_no_force_leaves_its_joint_where_it_is(mujoco_usd, world):
    hinge = "world/world/door_mount/door/joints/hinge"
    usd = usd_with_drive(world.usd, hinge, 40, 2, 0.25, max_force=0)
    backend = MujocoBackend()
    backend.load(UsdModel.from_layer(usd, world.source_path), 2_000_000)
    try:
        assert backend.read_joints((hinge,)).position == pytest.approx([0.0])
    finally:
        backend.close()


def test_a_cached_compiled_model_is_reused_without_recompiling(mujoco_usd, world, tmp_path, mocker):
    mocker.patch("dimos.sim2.physics.mujoco._MODEL_CACHE", tmp_path / "sim2-mjb")
    scene = UsdModel.from_layer(world.usd, world.source_path)
    first = MujocoBackend()
    first.configure_mounts([], {"*": 50})
    first.load(scene, 2_000_000)
    first_bodies, first_joints = first.body_ids, first.joint_ids
    first.close()

    mocker.patch(
        "dimos.sim2.mujoco.world.compile_world",
        side_effect=AssertionError("a cache hit must not recompile the world"),
    )
    mocker.patch(
        "dimos.sim2.description.scene_gravity",
        side_effect=AssertionError("a cache hit must not read the USD (pxr) for gravity"),
    )
    second = MujocoBackend()
    second.configure_mounts([], {"*": 50})
    second.load(scene, 2_000_000)
    try:
        assert second.body_ids == first_bodies
        assert second.joint_ids == first_joints
    finally:
        second.close()


def test_gravity_is_the_scenes(mujoco_usd, world):
    pxr = load_pxr()
    layer = layer_from(pxr, world.usd, "gravity test", world.source_path.parent)
    stage = pxr.Usd.Stage.Open(layer)
    gravity = pxr.UsdPhysics.Scene.Define(stage, "/PhysicsScene")
    gravity.CreateGravityDirectionAttr(pxr.Gf.Vec3f(0, 0, -1))
    gravity.CreateGravityMagnitudeAttr(1.62)
    moon = MujocoBackend()
    moon.load(UsdModel.from_layer(str(layer.ExportToString()), world.source_path), 2_000_000)
    try:
        assert moon.model.opt.gravity == pytest.approx((0, 0, -1.62))
    finally:
        moon.close()
