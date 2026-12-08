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

"""Exercise the typed connection input and the actual native-write code without CAN."""

from threading import Event
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.policy_tracker import load_actor
from dimos.control.tasks.trajectory_task.trajectory_task import TrajectoryExecutionStatus
from dimos.core.global_config import global_config
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.robot.manipulators.damiao import arm as device
from dimos.robot.manipulators.damiao.arm import DamiaoArm
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    DamiaoTeleopCoordinator,
    arm_declaration,
)
from dimos.robot.manipulators.dual_openyam import connection as driver
from dimos.robot.manipulators.dual_openyam.config import DUAL_OPENYAM, dual_openyam_arm_joints
from dimos.robot.manipulators.dual_openyam.connection import (
    DualOpenYamConnection,
    DualOpenYamConnectionConfig,
)
from dimos.robot.manipulators.dual_openyam.joints import DUAL_OPENYAM_JOINTS
from dimos.robot.manipulators.openyam.config import (
    OPENYAM_POLICY_MODEL_SHA256,
    OPENYAM_POLICY_MODEL_URI,
)
from dimos.utils.testing.waiting import wait_until

_NAMES = [f"arm/{name}" for name in DUAL_OPENYAM_JOINTS]
_Q = ((0.1, 0.8, 1.1, 0.3, -0.2, 0.4), (-0.2, 1.2, 0.7, -0.4, 0.1, -0.3))
_DQ = ((0.01, -0.02, 0.03, 0.04, -0.05, 0.06), (-0.06, 0.05, -0.04, 0.03, 0.02, -0.01))


def test_policy_configuration():
    config = DualOpenYamConnectionConfig(left_can_port="left", right_can_port="right")
    assert config.use_rl_policy is True
    assert config.model_uri == OPENYAM_POLICY_MODEL_URI
    assert config.model_sha256 == OPENYAM_POLICY_MODEL_SHA256
    with pytest.raises(ValueError, match="requires the OpenYAM RL policy"):
        DualOpenYamConnectionConfig(
            left_can_port="left",
            right_can_port="right",
            require_pose_policy=True,
            use_rl_policy=False,
        )
    with pytest.raises(ValueError, match="Cannot override"):
        DualOpenYamConnectionConfig(
            left_can_port="left", right_can_port="right", model_sha256="wrong"
        )


@pytest.fixture
def rig(mocker, request):
    settings = getattr(request, "param", {})
    connection = DualOpenYamConnection(
        source="arm",
        left_can_port="fake-left",
        right_can_port="fake-right",
        calibration="off",
        **settings,
    )
    clock = SimpleNamespace(wall=time.time(), mono=time.monotonic())
    mocker.patch.object(
        driver, "time", SimpleNamespace(time=lambda: clock.wall, monotonic=lambda: clock.mono)
    )
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.start")
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.serve_module_rpc")
    mocker.patch.object(connection, "_read_loop")  # Hand-step checks without losing startup wiring.
    groups = {
        f"{side}_arm": mocker.Mock(spec=device.can_motor_control.Arm) for side in ("left", "right")
    }
    groups.update(
        {
            f"{side}_gripper": mocker.Mock(spec=device.can_motor_control.Gripper)
            for side in ("left", "right")
        }
    )
    motors = [groups["left_arm"], groups["right_arm"]]
    jaws = [groups["left_gripper"], groups["right_gripper"]]
    for motor, q, dq in zip(motors, _Q, _DQ, strict=True):
        motor.positions.return_value = np.array(q)
        motor.velocities.return_value = np.array(dq)
        motor.torques.return_value = np.zeros(6)
    for jaw in jaws:
        jaw.opening = 0.5
    native = mocker.MagicMock()
    native.__getitem__.side_effect = groups.__getitem__
    mocker.patch.object(DamiaoArm, "_build", return_value=native)
    mocker.patch.object(DamiaoArm, "_make_can_bus", side_effect=AssertionError("CAN forbidden"))
    logs = [[], []]
    actors = [lambda obs: obs[:, -7:-1] + np.float32(0.01) for _ in range(2)]
    release = Event()
    configs = []

    def loader(config):
        index = len(configs)
        configs.append(config)
        if settings.get("model_uri") == "missing" and index == 1:
            raise ValueError("second actor unavailable")
        real = load_actor(config) if settings.get("model_uri") == OPENYAM_POLICY_MODEL_URI else None

        def actor(obs):
            logs[index].append(obs.copy())
            return (real or actors[index])(obs)

        return actor

    load = mocker.patch("dimos.control.policy_tracker.load_actor", side_effect=loader)
    commands, feedback = LocalTransport(), LocalTransport()
    ee = [LocalTransport(), LocalTransport()]
    recorded = LocalTransport()
    records = []
    recorded.subscribe(records.append)
    for side, transport in zip(("left", "right"), ee, strict=True):
        connection.set_transport(f"{side}_ee_pose_command", transport)
    connection.set_transport("policy_joint_command", recorded)
    connection.set_transport("position_command", commands)
    connection.set_transport("joint_state", feedback)

    def poll():
        with connection._hardware_lock:
            return connection._read_state()

    def send(indices, values, *, age=0.0):
        commands.publish(
            JointState(
                ts=clock.wall - age, name=[_NAMES[i] for i in indices], position=list(values)
            )
        )

    def advance(dt):
        clock.wall += dt
        clock.mono += dt

    try:
        if settings.get("model_uri") != "missing":
            connection.start()
            poll()
        yield SimpleNamespace(
            connection=connection,
            clock=clock,
            advance=advance,
            poll=poll,
            send=send,
            motors=motors,
            jaws=jaws,
            native=native,
            configs=configs,
            logs=logs,
            load=load,
            actors=actors,
            release=release,
            commands=commands,
            feedback=feedback,
            ee=ee,
            records=records,
        )
    finally:
        release.set()
        connection.stop()


def test_typed_mapping_history_and_actual_mit_rows(rig):
    assert len(rig.configs) == 2
    assert [(c.dof, c.observation_width) for c in rig.configs] == [(6, 318)] * 2
    assert all(c.expected_sha256 == OPENYAM_POLICY_MODEL_SHA256 for c in rig.configs)
    reading = rig.poll()
    np.testing.assert_array_equal(reading.position, [*_Q[0], *_Q[1], 0.5, 0.5])
    np.testing.assert_array_equal(reading.velocity, [*_DQ[0], *_DQ[1], 0, 0])
    rig.send([*range(6), 12], [*_Q[0], 0.25])
    wait_until(lambda: rig.motors[0].mit_control.called, timeout=1)
    assert not rig.logs[1]
    rig.motors[1].mit_control.assert_not_called()
    rig.jaws[0].set_opening.assert_called_once_with(0.25)
    rig.jaws[1].set_opening.assert_not_called()

    # Reversed, interleaved-by-resource arrival still uses names, not packet offsets.
    rig.advance(0.020)
    left_ref = tuple(np.asarray(_Q[0]) + 0.04)
    right_ref = tuple(np.asarray(_Q[1]) - 0.05)
    rig.send(reversed(range(14)), reversed([*left_ref, *right_ref, 0.4, 0.75]))
    wait_until(
        lambda: all(len(rows) >= count for rows, count in zip(rig.logs, (2, 1), strict=True)),
        timeout=1,
    )
    wait_until(
        lambda: rig.motors[0].mit_control.call_count == 2
        and rig.motors[1].mit_control.call_count == 1,
        timeout=1,
    )
    for index, ref in enumerate((left_ref, right_ref)):
        obs = rig.logs[index][-1][0]
        history = obs[:304].reshape(16, 19)
        np.testing.assert_allclose(history[-1, :6], _Q[index])
        np.testing.assert_allclose(history[-1, 6:12], _DQ[index])
        expected_prev = np.asarray(_Q[index]) + (0.01 if index == 0 else 0)
        np.testing.assert_allclose(history[-1, 12:18], expected_prev, atol=1e-7)
        assert history[:, -1].sum() == (2 if index == 0 else 1)
        np.testing.assert_allclose(obs[-14:-7], rig.configs[index].fk(ref), atol=1e-7)
        np.testing.assert_allclose(obs[-7:-1], ref)
        assert obs[-1] == 2
        rows = rig.motors[index].mit_control.call_args.args[0]
        np.testing.assert_array_equal(rows[:, 0], [50, 60, 50, 25, 15, 10])
        np.testing.assert_array_equal(rows[:, 1], [3, 4, 3, 2, 1, 0.8])
        np.testing.assert_allclose(rows[:, 2], np.asarray(ref) + 0.01)
        np.testing.assert_array_equal(rows[:, 3:], np.zeros((6, 2)))
    rig.jaws[1].set_opening.assert_called_once_with(0.75)


def test_partial_expired_replayed_and_jaw_traffic_do_not_authorize_arm(rig):
    rig.send([0, 12], [0.2, 0.25])
    assert "all six" in rig.connection.status().last_rejection
    rig.send(range(6, 12), _Q[1], age=0.11)
    rig.send(range(6, 12), _Q[1], age=-0.01)
    assert all(state.goal is None for state in rig.connection._policy_sides)
    rig.advance(0.01)
    rig.send(range(6), _Q[0], age=0.08)
    wait_until(lambda: rig.motors[0].mit_control.called, timeout=1)
    goal = rig.connection._policy_sides[0].goal
    rig.send(range(6), [0.3] * 6, age=0.08)
    assert rig.connection._policy_sides[0].goal is goal
    rig.advance(0.025)
    rig.send([12, 13], [0.7, 0.8])  # Only the expired left arm gets stock hold.
    assert rig.connection._policy_sides[0].goal is None
    rows = rig.motors[0].mit_control.call_args.args[0]
    np.testing.assert_array_equal(rows[:, 2], _Q[0])
    np.testing.assert_array_equal(rows[:, 0], DualOpenYamConnection.robot.buses[0].kp)
    assert rig.jaws[0].set_opening.call_count == 2
    rig.jaws[1].set_opening.assert_called_once_with(0.8)
    rig.motors[1].mit_control.assert_not_called()


@pytest.mark.parametrize("reason", ["halt", "deadline", "feedback_fault", "stop"])
def test_blocked_inference_cannot_cross_revocation(rig, mocker, reason):
    left, right = rig.motors
    entered, finished = Event(), Event()
    submit = rig.connection._submit_policy

    def observe_submit(state, goal, sample, action):
        try:
            return submit(state, goal, sample, action)
        finally:
            if state.bus == "left_arm":
                finished.set()

    # Tracker callbacks were bound at startup; wrap the final gate itself.
    rig.connection._policy_sides[0].tracker._submit = lambda *args: observe_submit(
        rig.connection._policy_sides[0], *args
    )

    def blocked(obs):
        entered.set()
        assert rig.release.wait(2)
        return obs[:, -7:-1]

    rig.actors[0] = blocked
    rig.send(range(6), _Q[0])
    assert entered.wait(1)
    rig.send(range(6, 12), _Q[1])
    wait_until(lambda: right.mit_control.called, timeout=1)
    if reason == "deadline":
        rig.advance(0.05)
        rig.send(range(6, 12), _Q[1])
        wait_until(lambda: right.mit_control.call_count == 2, timeout=1)
        rig.advance(0.055)
        rig.poll()
        assert rig.connection._policy_sides[1].goal is not None
        assert left.mit_control.call_count == 1
    elif reason == "feedback_fault":
        left.positions.side_effect = RuntimeError("feedback lost")
        with pytest.raises(RuntimeError, match="feedback lost"):
            rig.poll()
        rig.native.disable.assert_called_once()
    elif reason == "stop":
        # Stop joins workers; unblock only after stock hold has already fenced the result.
        original = rig.connection.halt

        def release_after_halt():
            original()
            rig.release.set()

        mocker.patch.object(rig.connection, "halt", side_effect=release_after_halt)
        rig.connection.stop()
        assert finished.is_set()
        assert left.mit_control.call_count == 1
        rig.native.disable.assert_called_once()
        return
    else:
        with rig.connection._hardware_lock:
            rig.connection.halt()
    hold_count = left.mit_control.call_count
    rig.release.set()
    assert finished.wait(1)
    assert left.mit_control.call_count == hold_count


def test_arm_inference_fault_holds_only_its_arm(rig):
    rig.actors[1] = lambda _: np.full((1, 6), np.nan, dtype=np.float32)
    rig.send(range(12), [*_Q[0], *_Q[1]])
    wait_until(lambda: all(arm.mit_control.called for arm in rig.motors), timeout=1)
    assert rig.connection._policy_sides[0].goal is not None
    assert rig.connection._policy_sides[1].goal is None
    np.testing.assert_array_equal(rig.motors[1].mit_control.call_args.args[0][:, 2], _Q[1])
    for jaw in rig.jaws:
        jaw.set_opening.assert_not_called()
    rig.native.disable.assert_not_called()


def test_new_references_do_not_extend_a_stalled_actors_last_write(rig):
    rig.send(range(6), _Q[0])
    wait_until(lambda: rig.motors[0].mit_control.called, timeout=1)
    state = rig.connection._policy_sides[0]
    first = state.goal
    assert first is not None
    entered = Event()

    def blocked(obs):
        entered.set()
        assert rig.release.wait(2)
        return obs[:, -7:-1]

    rig.actors[0] = blocked
    rig.advance(0.06)
    rig.send(range(6), _Q[0])
    assert entered.wait(1)
    assert state.goal.deadline > first.deadline
    rig.clock.mono = first.deadline
    rig.poll()
    assert state.goal is None
    assert rig.motors[0].mit_control.call_count == 2
    np.testing.assert_array_equal(rig.motors[0].mit_control.call_args.args[0][:, 2], _Q[0])
    rig.release.set()
    rig.motors[1].mit_control.assert_not_called()


@pytest.mark.parametrize("side", ["left", "right"])
def test_actor_joint_order_and_signs_match_the_dual_urdf(rig, side):
    # Compare changes in wrist orientation, removing the fixed terminal-frame
    # offset. Test each axis in isolation as well as combined nonzero poses.
    wrist = f"{side}_grasp_frame"
    dual_fk = PinocchioFK(
        DUAL_OPENYAM.model, dual_openyam_arm_joints(side), f"{side}_base", (wrist,)
    )
    actor_fk = rig.configs[0].fk

    def rotation(pose):
        return Rotation.from_quat(pose[3:], scalar_first=True)

    zero = (0.0,) * 6
    dual_zero = rotation(dual_fk.xyz_wxyz(zero, wrist))
    actor_zero = rotation(actor_fk(zero))
    for row in np.concatenate((np.eye(6) * 0.2, np.array(_Q))):
        q = tuple(row)
        dual_delta = rotation(dual_fk.xyz_wxyz(q, wrist)) * dual_zero.inv()
        actor_delta = rotation(actor_fk(q)) * actor_zero.inv()
        assert (dual_delta.inv() * actor_delta).magnitude() < 2e-5


def test_hold_failure_disables_the_shared_device(rig):
    rig.motors[1].mit_control.side_effect = RuntimeError("MIT write lost")
    rig.send(range(6, 12), _Q[1])
    wait_until(lambda: rig.native.disable.called, timeout=1)
    assert rig.connection._fault is not None
    assert all(side.goal is None for side in rig.connection._policy_sides)
    rig.motors[0].mit_control.assert_not_called()


@pytest.mark.parametrize("rig", [{"use_rl_policy": False}, {"config_writes": True}], indirect=True)
def test_stock_fallback_uses_no_actor_and_keeps_partial_command(rig):
    rig.load.assert_not_called()
    rig.send([0, 13], [0.3, 0.8])
    assert rig.motors[0].mit_control.call_args.args[0][0, 2] == 0.3
    assert rig.motors[1].mit_control.call_args.args[0][0, 2] == _Q[1][0]
    rig.jaws[1].set_opening.assert_called_once_with(0.8)


@pytest.mark.parametrize("rig", [{"model_uri": "missing"}], indirect=True)
def test_second_actor_start_failure_joins_first_before_any_device_io(rig, mocker):
    close = mocker.spy(driver.PolicyTracker, "close")
    with pytest.raises(ValueError, match="second actor unavailable"):
        rig.connection.start()
    close.assert_called_once()
    assert not close.call_args.args[0]._thread.is_alive()
    rig.native.connect.assert_not_called()
    rig.native.enable.assert_not_called()


@pytest.mark.self_hosted
@pytest.mark.parametrize("rig", [{"model_uri": OPENYAM_POLICY_MODEL_URI}], indirect=True)
def test_pinned_actor_submits_both_sides_on_cpu(rig):
    rig.send(range(14), [*_Q[0], *_Q[1], 0.3, 0.7])
    wait_until(lambda: all(arm.mit_control.called for arm in rig.motors), timeout=1)
    for index, motor in enumerate(rig.motors):
        rows = motor.mit_control.call_args.args[0]
        assert rows.shape == (6, 5)
        np.testing.assert_array_equal(rows[:, 0], [50, 60, 50, 25, 15, 10])
        assert np.max(np.abs(rows[:, 2] - np.asarray(_Q[index]))) < 0.5


def test_coordinator_estop_silences_commands_until_connection_deadman(rig, mocker):
    # Real coordinator and stream subscriptions, deterministic hand-stepped ticks.
    from dimos.control import coordinator as coordinator_module, tick_loop

    mocker.patch.object(global_config, "simulation", "")
    mocker.patch.object(tick_loop.TickLoop, "_loop")
    clock = SimpleNamespace(
        time=lambda: rig.clock.wall,
        monotonic=lambda: rig.clock.mono,
        perf_counter=time.perf_counter,
    )
    for module in (coordinator_module, tick_loop):
        mocker.patch.object(module, "time", clock)
    coordinator = DamiaoTeleopCoordinator(
        instance_name="ControlCoordinator",
        connections=[arm_declaration(DualOpenYamConnection)],
        tasks=[],
        zero_stiffness_joints=[],
    )
    for port, transport in {
        "arm_position_command": rig.commands,
        "arm_joint_state": rig.feedback,
        "joint_command": LocalTransport(),
    }.items():
        coordinator.set_transport(port, transport)
    packets = []
    rig.commands.subscribe(packets.append)
    try:
        coordinator.start()
        reading = rig.poll()
        rig.feedback.publish(
            JointState(
                ts=time.time(), name=_NAMES, position=reading.position, velocity=reading.velocity
            )
        )
        coordinator._tick_loop._tick()
        assert len(packets) == 1
        wait_until(lambda: all(arm.mit_control.called for arm in rig.motors), timeout=1)
        assert coordinator.set_estop(True)
        coordinator._tick_loop._tick()
        assert len(packets) == 1
        rig.advance(0.11)
        rig.poll()
        assert rig.connection.status().deadman_fired
        for i, arm in enumerate(rig.motors):
            assert arm.mit_control.call_count == 2
            np.testing.assert_array_equal(arm.mit_control.call_args.args[0][:, 2], _Q[i])
    finally:
        coordinator.stop()


@pytest.mark.parametrize("rig", [{"require_pose_policy": True}], indirect=True)
def test_dual_pose_priority_and_recorded_actions(rig):
    def actor(index):
        return lambda obs: np.asarray([_Q[index]], dtype=np.float32) + np.float32(0.01)

    rig.actors[:] = [actor(0), actor(1)]
    assert rig.records[-1].name == _NAMES
    for index in (0, 1):
        xyz = (0.35 + 0.03 * index, 0.05, 0.25)
        pose = PoseStamped(
            ts=rig.clock.wall, frame_id="base", position=xyz, orientation=(0, 0, 0, 1)
        )
        rig.ee[index].publish(pose)
        wait_until(lambda index=index: rig.motors[index].mit_control.call_count == 1, timeout=1)
        if index == 0:
            rig.motors[1].mit_control.assert_not_called()
        np.testing.assert_allclose(rig.logs[index][-1][0, -14:-7], (*xyz, 1, 0, 0, 0))
        np.testing.assert_array_equal(rig.logs[index][-1][0, -7:], np.zeros(7))
        # Main's competing scalar release hold must not replace the Cartesian goal.
        rig.send([*range(6 * index, 6 * index + 6), 12 + index], [*_Q[index], 0.7])
        assert type(rig.connection._policy_sides[index].goal).__name__ == "PoseGoal"
        np.testing.assert_allclose(
            rig.records[-1].position[6 * index : 6 * index + 6], np.asarray(_Q[index]) + 0.01
        )
        assert rig.records[-1].position[12 + index] == 0.7


@pytest.mark.parametrize(
    "rig,overshoot,rollout",
    [
        ({"require_pose_policy": True}, False, False),
        ({"require_pose_policy": True}, False, True),
        ({"require_pose_policy": True}, True, False),
        pytest.param(
            {"require_pose_policy": True, "model_uri": OPENYAM_POLICY_MODEL_URI},
            False,
            False,
            marks=pytest.mark.self_hosted,
        ),
    ],
    indirect=["rig"],
)
def test_quest_tick_routes_both_actor_tcp_goals(rig, mocker, overshoot, rollout):
    from dimos.control import connection_source, coordinator as coordinator_module, tick_loop
    from dimos.control.tasks import pose_target_ik
    from dimos.msgs.std_msgs.Float32 import Float32
    from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState
    from dimos.robot.manipulators.dual_openyam.blueprints.learning_collection import (
        dual_openyam_quest_collection,
    )
    from dimos.robot.manipulators.dual_openyam.blueprints.learning_rollout import (
        dual_openyam_lerobot_quest_rollout,
    )
    from dimos.teleop.webxr.controller_types import Buttons

    mocker.patch.object(tick_loop.TickLoop, "_loop")
    clock = SimpleNamespace(
        time=lambda: rig.clock.wall,
        monotonic=lambda: rig.clock.mono,
        perf_counter=lambda: rig.clock.mono,
    )
    for module in (connection_source, coordinator_module, tick_loop, pose_target_ik):
        mocker.patch.object(module, "time", clock)
    warnings = mocker.spy(coordinator_module.logger, "warning")
    tick_errors = mocker.spy(tick_loop.logger, "error")
    blueprint = (
        dual_openyam_lerobot_quest_rollout if rollout else dual_openyam_quest_collection
    ).solidify()
    [atom] = [atom for atom in blueprint.active_blueprints if atom.name == "ControlCoordinator"]
    coordinator = atom.module(**atom.kwargs)
    buttons, left, right = LocalTransport(), LocalTransport(), LocalTransport()
    left_jaw, right_jaw, commanded = LocalTransport(), LocalTransport(), LocalTransport()
    task_packets = []
    commanded.subscribe(task_packets.append)
    for port, transport in {
        "arm_position_command": rig.commands,
        "arm_joint_state": rig.feedback,
        "left_ee_pose_command": rig.ee[0],
        "right_ee_pose_command": rig.ee[1],
        "teleop_buttons": buttons,
        "left_gripper_command": left_jaw,
        "right_gripper_command": right_jaw,
        "coordinator_joint_command": commanded,
        "joint_command": LocalTransport(),
        "left_cartesian_command": left,
        "right_cartesian_command": right,
    }.items():
        coordinator.set_transport(port, transport)
    feedback_q = [list(q) for q in _Q]
    if overshoot:
        feedback_q[0][3] = 1.6515983825436784
        rig.motors[0].positions.return_value = np.array(feedback_q[0])
    rig.actors[:] = [lambda obs: obs[:, 285:291].copy()] * 2
    try:
        coordinator.start()
        assert not coordinator.task_invoke("operator_hold", "get_status").on
        for side in ("left", "right"):
            assert [
                task.name for task, _, _ in coordinator._routes[f"{side}_cartesian_command"]
            ] == [f"teleop_dual_openyam_{side}"]
        assert not any(
            "Port already has a 'direct' task" in str(call) for call in warnings.call_args_list
        )

        def publish_feedback():
            reading = rig.poll()
            rig.feedback.publish(
                JointState(
                    ts=rig.clock.wall,
                    name=_NAMES,
                    position=reading.position,
                    velocity=reading.velocity,
                )
            )
            return reading

        reading = publish_feedback()
        packets = []
        rig.commands.subscribe(packets.append)

        def left_elbow_target():
            packet = packets[-1]
            return packet.position[packet.name.index("arm/left_joint4")]

        if rollout:
            coordinator._tick_loop._tick()  # Consume the initial feedback before admitting a plan.
            rig.advance(0.01)
            rig.poll()
            start = [*feedback_q[0], *feedback_q[1], *reading.position[12:]]
            plan = JointTrajectory(
                joint_names=_NAMES,
                points=[
                    TrajectoryPoint(positions=start, velocities=[0.0] * 14),
                    TrajectoryPoint(time_from_start=1.0, positions=start, velocities=[0.0] * 14),
                ],
            )
            assert coordinator.execute_trajectory(plan).status is TrajectoryExecutionStatus.ACCEPTED
            coordinator._tick_loop._tick()
            wait_until(lambda: all(m.mit_control.called for m in rig.motors), timeout=1)
            assert all(isinstance(s.goal, driver.JointGoal) for s in rig.connection._policy_sides)
            rig.advance(0.01)
            rig.poll()

        def trajectory_state():
            return coordinator.task_invoke("joint_trajectory", "get_status", {"t_now": None}).state

        grip = Buttons()
        grip.left_grip = grip.right_grip = True
        buttons.publish(grip)
        if rollout:
            # Jaw commands alone must preempt the trajectory, before either pose arrives.
            left_jaw.publish(Float32(data=0.25))
            right_jaw.publish(Float32(data=0.75))
            coordinator._tick_loop._tick()
            assert trajectory_state() is TrajectoryState.ABORTED
            for jaw, opening in zip(rig.jaws, (0.25, 0.75), strict=True):
                jaw.set_opening.assert_called_with(pytest.approx(opening))
            rig.advance(0.01)
            rig.poll()

        mit_counts = [motor.mit_control.call_count for motor in rig.motors]
        left.publish(PoseStamped(position=(0.1, 0.0, 0.0)))
        right.publish(PoseStamped(position=(0.2, 0.0, 0.0)))
        records_before_tick = len(rig.records)
        coordinator._tick_loop._tick()
        wait_until(
            lambda: all(
                motor.mit_control.call_count > before
                for motor, before in zip(rig.motors, mit_counts, strict=True)
            ),
            timeout=1,
        )
        for index, config in enumerate(rig.configs):
            goal = rig.connection._policy_sides[index].goal
            assert isinstance(goal, driver.PoseGoal)
            np.testing.assert_allclose(goal.target, config.fk(tuple(feedback_q[index])), atol=1e-7)
            np.testing.assert_array_equal(rig.logs[index][-1][0, -7:], np.zeros(7))
        if rollout:
            assert trajectory_state() is TrajectoryState.ABORTED
            buttons.publish(Buttons())
            rig.advance(0.11)
            publish_feedback()
            assert not any(s.goal for s in rig.connection._policy_sides)
            coordinator._tick_loop._tick()
            assert trajectory_state() is TrajectoryState.ABORTED
            # Expiry must leave an idle hold at the manual target, not an open command.
            rig.advance(0.15)
            for jaw in rig.jaws:
                jaw.set_opening.reset_mock()
            reading = publish_feedback()  # Fake measurements are still at 0.5 opening.
            before_idle = len(task_packets)
            coordinator._tick_loop._tick()
            idle_joints = {name for packet in task_packets[before_idle:] for name in packet.name}
            for jaw, opening in zip(rig.jaws, (0.25, 0.75), strict=True):
                jaw.set_opening.assert_called_once_with(pytest.approx(opening))

            rig.actors[:] = [lambda obs: obs[:, -7:-1].copy()] * 2
            start = list(reading.position)
            end = start.copy()
            for index, delta in ((0, 0.02), (6, -0.02), (12, 0.02), (13, -0.02)):
                end[index] += delta
            resumed = JointTrajectory(
                joint_names=_NAMES,
                points=[
                    TrajectoryPoint(positions=start, velocities=[0.0] * 14),
                    TrajectoryPoint(time_from_start=0.5, positions=end, velocities=[0.0] * 14),
                ],
            )
            assert (
                coordinator.execute_trajectory(resumed).status is TrajectoryExecutionStatus.ACCEPTED
            )
            rig.advance(0.01)
            publish_feedback()
            coordinator._tick_loop._tick()
            assert trajectory_state() is TrajectoryState.EXECUTING
            assert not set(_NAMES[12:]).intersection(idle_joints)

            for _ in range(6):
                rig.advance(0.1)
                publish_feedback()
                coordinator._tick_loop._tick()
                assert trajectory_state() in (TrajectoryState.EXECUTING, TrajectoryState.COMPLETED)
            assert trajectory_state() is TrajectoryState.COMPLETED
            packet = task_packets[-1]
            assert dict(zip(packet.name, packet.position, strict=True)) == pytest.approx(
                dict(zip(_NAMES, end, strict=True))
            )
            arm_targets = (end[:6], end[6:12])
            for state, target in zip(rig.connection._policy_sides, arm_targets, strict=True):
                assert isinstance(state.goal, driver.JointGoal)
                assert state.goal.target == pytest.approx(target)
            wait_until(
                lambda: all(
                    np.allclose(motor.mit_control.call_args.args[0][:, 2], target)
                    for motor, target in zip(rig.motors, arm_targets, strict=True)
                ),
                timeout=1,
            )
            for jaw, opening in zip(rig.jaws, end[12:], strict=True):
                jaw.set_opening.assert_called_with(pytest.approx(opening))
        if overshoot:
            assert left_elbow_target() == 1.5708
            # The actor sees the raw feedback and its MIT setpoint is not the
            # bounded scalar hold. Match the actor's float32 output exactly.
            q_des = float(np.float32(feedback_q[0][3]))
            assert rig.logs[0][0][0, 288] == q_des
            wait_until(
                lambda: len(rig.records) > records_before_tick
                and rig.records[-1].position[3] == q_des,
                timeout=1,
            )
            assert rig.motors[0].mit_control.call_args.args[0][3, 2] == q_des
            assert coordinator.get_joint_positions()["arm/left_joint4"] == feedback_q[0][3]
            # The next actor output pulls the joint back in while feedback is still overshot.
            rig.actors[0] = lambda _: np.array([_Q[0]], dtype=np.float32)
            rig.advance(0.01)
            rig.poll()
            recovered_q_des = float(np.float32(_Q[0][3]))
            wait_until(lambda: rig.records[-1].position[3] == recovered_q_des, timeout=1)
            assert rig.motors[0].mit_control.call_args.args[0][3, 2] == recovered_q_des
            assert rig.logs[0][-1][0, 300] == q_des  # Previous issued joint4 setpoint.

            buttons.publish(Buttons())
            rig.advance(0.11)
            rig.poll()
            coordinator._tick_loop._tick()
            assert left_elbow_target() == 1.5708
            coordinator.task_invoke("operator_hold", "request", {"route": "manual"})
            coordinator._tick_loop._tick()
            assert left_elbow_target() == 1.5708
            coordinator.task_invoke("operator_hold", "acknowledge")

            # Use the same bounded start a Home plan produces. The execution
            # ramp must not seed its outgoing commands with the raw overshoot.
            start = [*feedback_q[0], *feedback_q[1]]
            start[3] = 1.5708
            plan = JointTrajectory(
                joint_names=_NAMES[:12],
                points=[
                    TrajectoryPoint(positions=start, velocities=[0.0] * 12),
                    TrajectoryPoint(
                        time_from_start=1.0, positions=[*_Q[0], *_Q[1]], velocities=[0.0] * 12
                    ),
                ],
            )
            assert coordinator.execute_trajectory(plan).status is TrajectoryExecutionStatus.ACCEPTED
            coordinator._tick_loop._tick()
            assert left_elbow_target() == 1.5708
            rig.advance(0.01)
            coordinator._tick_loop._tick()
            assert _Q[0][3] < left_elbow_target() < 1.5708
        assert not tick_errors.called
        assert coordinator.set_estop(True)
        coordinator._tick_loop._tick()
        rig.advance(0.11)
        rig.poll()
        assert not any(state.goal for state in rig.connection._policy_sides)
    finally:
        coordinator.stop()
