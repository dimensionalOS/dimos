# Copyright 2025-2026 Dimensional Inc.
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

"""Tests for ``ConnectionSource``: reading messages in, complete commands out."""

from __future__ import annotations

from collections.abc import Collection
import math
from pathlib import Path
import tempfile

import pytest

from dimos.control._control_test_helpers import fake_arm_model
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.contract.limits import PD_INTERFACES, movable_joints
from dimos.control.task import ControlMode, MotorCommand
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.assets.model import JointDescription, RobotModel
from dimos.utils.testing.waiting import wait_until

J1 = "arm/joint1"
J2 = "arm/joint2"
GRIPPER = "arm/gripper"
TIMEOUT = 0.1


def model_of(*joints: tuple[str, float, float]) -> RobotModel:
    """A model of some turning joints, each (name, lower, upper) in radians, one after another."""
    links = "".join(f'<link name="link{i}"/>' for i in range(len(joints) + 1))
    xml = "".join(
        f'<joint name="{name}" type="revolute"><parent link="link{i}"/>'
        f'<child link="link{i + 1}"/><limit lower="{lo}" upper="{hi}" velocity="2.0" '
        f'effort="50.0"/></joint>'
        for i, (name, lo, hi) in enumerate(joints)
    )
    path = Path(tempfile.mkdtemp(prefix="arm_")) / "arm.urdf"
    path.write_text(f'<robot name="arm">{links}{xml}</robot>')
    return RobotModel.from_file(path)


#: Two arm joints limited to +-1 rad, and another robot's joint in the same model.
ARM_MODEL = model_of((J1, -1.0, 1.0), (J2, -1.0, 1.0), ("other/joint1", -1.0, 1.0))
#: One arm joint, and a gripper that opens 0 to 0.1.
GRIPPER_MODEL = model_of((J1, -1.0, 1.0), (GRIPPER, 0.0, 0.1))


def test_explicit_mounted_imu_frame_is_required_without_changing_logical_source() -> None:
    declaration = ConnectionConfig(
        source="arm",
        model=ARM_MODEL,
        joint_commands={J1: (Interface.POSITION,)},
        imu_frame="scene/robot/pelvis",
    )
    source = ConnectionSource(declaration, ["position_command"], ["joint_state", "imu"], 1.0)
    source.on_message("imu", Imu(frame_id="arm/imu"))
    assert "imu" in source.unreported()
    source.on_message("imu", Imu(frame_id="scene/robot/pelvis", orientation=Quaternion(0, 0, 0, 1)))
    assert source.read_sensors()["arm/imu"]["qw"] == 1.0
    assert "imu" not in source.unreported()


def arm(
    commands: Collection[str] = ("position_command", "velocity_command"),
    readings: Collection[str] = ("joint_state",),
    model: RobotModel | None = ARM_MODEL,
    timeout: float = TIMEOUT,
    zero_stiffness_joints: Collection[str] = (),
) -> ConnectionSource:
    """The arm behind a connection module, with no reading yet."""
    interfaces = tuple(
        i
        for port, i in (
            ("position_command", Interface.POSITION),
            ("velocity_command", Interface.VELOCITY),
        )
        if port in commands
    )
    declaration = ConnectionConfig(
        source="arm",
        model=model,
        joint_commands={
            joint.name: interfaces
            for joint in movable_joints(model)
            if joint.name.startswith("arm/")
        }
        if model
        else {"joint1": interfaces},
    )
    return ConnectionSource(
        declaration, commands, readings, timeout, zero_stiffness_joints=zero_stiffness_joints
    )


def base(readings: Collection[str] = ("joint_state",)) -> ConnectionSource:
    """A base called "go2" with native body-rate feedback and no pose dependency."""
    names = ("go2/base_forward", "go2/base_lateral", "go2/base_turn")
    # Control-only axes carrying limits, not geometric odometry coordinates.
    model = fake_arm_model().with_added_joints(
        *(
            JointDescription(
                name=name,
                type=kind,
                parent_link="link0",
                child_link=f"body_axis_{index}",
                velocity=limit,
                acceleration=1.0,
            )
            for index, (name, kind, limit) in enumerate(
                zip(
                    names,
                    ("prismatic", "prismatic", "continuous"),
                    (1.0, 0.5, 2.0),
                    strict=True,
                )
            )
        )
    )
    config = ConnectionConfig(
        source="go2",
        model=model,
        joint_commands={name: (Interface.VELOCITY,) for name in names},
    )
    return ConnectionSource(config, ["velocity_command"], readings, TIMEOUT)


def reading(*positions: float) -> JointState:
    """The arm's joint positions, joint1 first."""
    return JointState(name=[J1, J2][: len(positions)], position=list(positions))


def arm_at(
    *positions: float,
    commands: Collection[str] = ("position_command", "velocity_command"),
    timeout: float = TIMEOUT,
) -> ConnectionSource:
    """The arm after one reading of its two joints."""
    source = arm(commands=commands, timeout=timeout)
    source.on_message("joint_state", reading(*positions))
    return source


def test_joints_come_from_the_model_under_the_robots_name() -> None:
    source = arm()

    assert source.joint_names == [J1, J2]
    assert source.command_ports == ["position_command", "velocity_command"]
    assert source.reading_ports == ["joint_state"]
    assert base().command_ports == ["velocity_command"]
    assert base().reading_ports == ["joint_state"]


def test_joints_and_sensors_come_from_readings() -> None:
    source = arm(readings=("joint_state", "imu"))
    source.on_message("joint_state", reading(0.3, -0.2))
    source.on_message("imu", Imu(orientation=Quaternion(0.0, 0.0, 0.0, 1.0), frame_id="imu"))

    joints = source.read_joints()
    assert joints.joint_positions == {J1: 0.3, J2: -0.2}
    # Not reported, so left out rather than read as 0.0.
    assert joints.get_velocity(J1) is None
    sensors = source.read_sensors()
    assert list(sensors) == ["arm/imu"]
    assert sensors["arm/imu"]["qw"] == 1.0
    assert len(sensors["arm/imu"]) == 10


def test_source_stamps_stay_with_the_values_read_for_a_tick() -> None:
    source = arm(readings=("joint_state", "imu"))
    msg = reading(0.3, -0.2)
    msg.ts = 100.0
    source.on_message("joint_state", msg)
    source.on_message("imu", Imu(ts=100.005, frame_id="imu"))
    joints, sensors = source.read_joints(), source.read_sensor_snapshot()
    source.on_message("imu", Imu(ts=100.015, frame_id="imu"))
    msg.ts = 100.02
    source.on_message("joint_state", msg)
    assert joints.source_timestamps == {"arm": 100.0}
    assert sensors.source_timestamps == {"arm/imu": 100.005}
    assert source.read_joints().source_timestamps == {"arm": 100.02}
    assert source.read_sensor_snapshot().source_timestamps == {"arm/imu": 100.015}


def test_every_joint_state_message_counts() -> None:
    source = arm(model=GRIPPER_MODEL)

    source.on_message("joint_state", JointState(name=[J1], position=[0.3], effort=[1.5]))
    assert not source.ready_for_control()
    source.on_message("joint_state", JointState(name=[GRIPPER], position=[0.05]))

    assert source.ready_for_control()
    joints = source.read_joints()
    assert joints.joint_positions == {J1: 0.3, GRIPPER: 0.05}
    assert joints.joint_efforts == {J1: 1.5}


def test_other_robots_and_bad_messages_are_ignored() -> None:
    source = arm_at(0.3, 0.0)

    source.on_message("joint_state", JointState(name=["other/joint1"], position=[0.9]))
    source.on_message("joint_state", JointState(name=[J1, J2], position=[0.9]))

    assert source.read_joints().joint_positions == {J1: 0.3, J2: 0.0}


def test_not_ready_until_everything_has_reported() -> None:
    source = arm()
    assert not source.ready_for_control()
    assert source.unreported() == ["joint_state"]

    source.on_message("joint_state", reading(0.3))
    assert not source.ready_for_control()
    assert source.unreported() == ["joint_state"]

    source.on_message("joint_state", reading(0.3, 0.0))
    assert source.ready_for_control()
    assert source.unreported() == []


def test_with_no_task_every_joint_is_held_where_it_is() -> None:
    source = arm_at(0.3, -0.2)

    assert source.command({}) == {f"{J1}/position": 0.3, f"{J2}/position": -0.2}


def test_task_values_are_sent_and_the_other_joints_held() -> None:
    source = arm_at(0.3, -0.2)

    assert source.command({J1: (0.5, ControlMode.POSITION)}) == {
        f"{J1}/position": 0.5,
        f"{J2}/position": -0.2,
    }

    # Once the task stops, the joint stays at what it was last told, not
    # wherever it has got to.
    source.on_message("joint_state", reading(0.45, -0.2))
    assert source.command({})[f"{J1}/position"] == 0.5


def test_a_position_outside_its_limit_is_refused_and_the_holds_kept() -> None:
    """A refused tick leaves the holds alone, so stopping the task afterwards
    does not move the robot to what was refused."""
    source = arm_at(0.2, -0.2)
    assert source.command({J1: (0.4, ControlMode.POSITION), J2: (0.1, ControlMode.POSITION)}) == {
        f"{J1}/position": 0.4,
        f"{J2}/position": 0.1,
    }

    with pytest.raises(ValueError, match="outside"):
        source.command({J1: (1.5, ControlMode.POSITION), J2: (0.7, ControlMode.POSITION)})

    assert source.command({}) == {f"{J1}/position": 0.4, f"{J2}/position": 0.1}


def test_velocity_winners_then_hold_where_each_joint_stopped() -> None:
    source = arm_at(0.3, -0.2)
    source.command({J1: (0.1, ControlMode.POSITION)})

    assert source.command({J1: (0.2, ControlMode.VELOCITY), J2: (0.0, ControlMode.VELOCITY)}) == {
        f"{J1}/velocity": 0.2,
        f"{J2}/velocity": 0.0,
    }

    source.on_message("joint_state", reading(0.6, -0.1))
    assert source.command({}) == {f"{J1}/position": 0.6, f"{J2}/position": -0.1}


def test_a_held_position_stays_inside_the_models_limit() -> None:
    source = arm_at(1.0001, 0.0)

    assert source.command({})[f"{J1}/position"] == 1.0


def test_a_joint_that_cannot_take_a_position_gets_zero_velocity() -> None:
    source = arm_at(0.3, 0.0, commands=("velocity_command",))

    assert source.command({}) == {f"{J1}/velocity": 0.0, f"{J2}/velocity": 0.0}


def test_a_task_driving_a_joint_in_a_way_it_does_not_accept_raises() -> None:
    source = arm_at(0.3, 0.0, commands=("position_command",))

    with pytest.raises(ValueError, match="velocity"):
        source.command({J1: (0.2, ControlMode.VELOCITY)})
    motor = MotorCommand(position=0.2, velocity=None, effort=None, stiffness=10, damping=None)
    with pytest.raises(ValueError, match="takes no MOTOR_COMMAND output"):
        source.command({J1: (motor, ControlMode.MOTOR_COMMAND)})


def test_each_kind_of_command_goes_to_its_own_port() -> None:
    source = arm_at(0.3, 0.0)

    held = source.command({J1: (0.5, ControlMode.POSITION)})
    (positions,) = source.command_messages(held, ts=1.0)
    assert positions.port == "position_command"
    assert list(positions.message.name) == [J1, J2]
    assert list(positions.message.position) == [0.5, 0.0]
    assert list(positions.message.velocity) == []

    moving = source.command({J1: (0.2, ControlMode.VELOCITY), J2: (0.0, ControlMode.VELOCITY)})
    (velocities,) = source.command_messages(moving, ts=1.0)
    assert velocities.port == "velocity_command"
    assert list(velocities.message.name) == [J1, J2]
    assert list(velocities.message.velocity) == [0.2, 0.0]
    assert list(velocities.message.position) == []


def test_body_rate_feedback_is_ready_without_positions_or_odometry() -> None:
    source = base()
    names = source.joint_names
    source.on_message("joint_state", JointState(name=names, velocity=[0.4, 0.0, 0.0]))
    assert source.ready_for_control()
    assert source.read_joints().joint_positions == {}
    assert source.read_joints().joint_velocities[names[0]] == 0.4
    values = source.command({})
    (message,) = source.command_messages(values, ts=1.0)
    assert message.port == "velocity_command"
    assert message.message.name == names
    assert message.message.velocity == [0.0, 0.0, 0.0]


@pytest.mark.parametrize(
    "mode,value,error",
    [
        (ControlMode.POSITION, 0.5, "cannot be told its position"),
        (ControlMode.VELOCITY, math.nan, "not a finite speed"),
    ],
)
def test_invalid_velocity_alias_commands_are_rejected(
    mode: ControlMode, value: float, error: str
) -> None:
    with pytest.raises(ValueError, match=error):
        base().command({"go2/base_forward": (value, mode)})


def test_one_velocity_winner_does_not_switch_an_idle_joints_interface() -> None:
    source = arm(commands=("position_command", "velocity_command"))
    source.on_message("joint_state", reading(0.2, -0.2))
    source.command({})
    values = source.command({J1: (0.3, ControlMode.VELOCITY)})
    assert values[f"{J1}/velocity"] == 0.3
    assert values[f"{J2}/position"] == -0.2
    assert f"{J2}/velocity" not in values


def test_live_sensor_traffic_cannot_refresh_joint_feedback(monkeypatch: pytest.MonkeyPatch) -> None:
    clock = [1000.0]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    source = base(readings=("joint_state", "imu"))
    feedback = JointState(name=source.joint_names, velocity=[0.4, 0.0, 0.0])
    source.on_message("joint_state", feedback)
    source.on_message("imu", Imu(frame_id="imu"))
    assert source.ready_for_control()
    for _ in range(4):
        clock[0] += 0.04
        source.on_message("imu", Imu(frame_id="imu"))
    assert not source.ready_for_control()
    assert source.read_joints().joint_velocities == {}
    assert source.read_joints().joint_command_interfaces == {
        name: frozenset({Interface.VELOCITY}) for name in source.joint_names
    }
    source.on_message("joint_state", feedback)
    assert source.ready_for_control()


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_nonfinite_joint_packets_do_not_refresh_feedback(bad: float) -> None:
    source = base()
    source.on_message("joint_state", JointState(name=source.joint_names, velocity=[0.4, 0.0, bad]))
    assert not source.ready_for_control()
    assert source.read_joints().joint_positions == {}


def test_declaration_not_ports_authorizes_interfaces() -> None:
    source = ConnectionSource(
        ConnectionConfig(
            source="arm",
            model=ARM_MODEL,
            joint_commands={J1: (Interface.POSITION,), J2: (Interface.VELOCITY,)},
        ),
        ["position_command", "velocity_command"],
        ["joint_state"],
        TIMEOUT,
    )
    source.on_message("joint_state", reading(0.2, -0.2))
    assert source.command({J2: (0.3, ControlMode.VELOCITY)}) == {
        f"{J1}/position": 0.2,
        f"{J2}/velocity": 0.3,
    }
    with pytest.raises(ValueError, match="bound|range|above|outside"):
        source.command({J2: (9.0, ControlMode.VELOCITY)})
    with pytest.raises(ValueError, match="cannot be told its velocity"):
        source.command({J1: (0.3, ControlMode.VELOCITY)})


def test_a_robot_that_goes_quiet_is_held_where_it_is_when_it_comes_back() -> None:
    source = arm_at(0.3, 0.0, timeout=0.05)
    source.command({J1: (0.5, ControlMode.POSITION)})

    wait_until(lambda: not source.ready_for_control(), timeout=2.0)
    # Its joints stay in what tasks see.
    assert source.read_joints().joint_positions[J1] == 0.3

    # Back with only part of a reading: it waits for the rest.
    source.on_message("joint_state", reading(0.8))
    assert not source.ready_for_control()
    source.on_message("joint_state", reading(0.8, 0.0))
    assert source.ready_for_control()
    assert source.command({})[f"{J1}/position"] == 0.8


def test_dropped_holds_are_taken_again_from_the_next_whole_reading() -> None:
    source = arm_at(0.3, 0.0)
    source.command({J1: (0.5, ControlMode.POSITION)})
    # Halted short of where it was told to go.
    source.on_message("joint_state", reading(0.4, 0.0))

    source.drop_holds()

    # The last reading may predate the halt, so it waits for a whole new one.
    assert not source.ready_for_control()
    assert source.read_joints().joint_positions[J1] == 0.4
    source.on_message("joint_state", reading(0.42))
    assert not source.ready_for_control()
    source.on_message("joint_state", reading(0.42, 0.0))
    assert source.ready_for_control()
    assert source.command({})[f"{J1}/position"] == 0.42


def test_a_robot_it_cannot_drive_is_refused() -> None:
    with pytest.raises(ValueError, match="reports nothing"):
        arm(readings=())
    with pytest.raises(ValueError, match="told nothing|all five PD interfaces"):
        arm(commands=("motor_command",))
    with pytest.raises(ValueError, match="cannot be held"):
        arm(commands=("position_command",), readings=("odom",))
    with pytest.raises(ValueError, match="told nothing"):
        arm(commands=("cmd_vel",), readings=("joint_state",))
    with pytest.raises(ValueError, match="no model"):
        arm(model=None)
    with pytest.raises(ValueError, match="another source"):
        ConnectionSource(
            ConnectionConfig(
                source="nobody", model=ARM_MODEL, joint_commands={J1: (Interface.POSITION,)}
            ),
            ["position_command"],
            ["joint_state"],
            TIMEOUT,
        )


def test_a_reading_in_another_robots_frame_is_dropped() -> None:
    source = arm(readings=("joint_state", "imu"))
    source.on_message("joint_state", reading(0.1, 0.2))
    source.on_message("imu", Imu(frame_id="other/imu"))
    assert not source.ready_for_control()
    assert source.unreported() == ["imu"]
    source.on_message("imu", Imu(frame_id="arm/imu"))
    assert source.ready_for_control()


def test_declared_zero_stiffness_joints_are_kept_for_tasks() -> None:
    source = arm(zero_stiffness_joints=[J1])

    assert source.zero_stiffness_joints == frozenset({J1})
    assert arm().zero_stiffness_joints == frozenset()


def test_declared_zero_stiffness_joint_must_be_in_the_model() -> None:
    with pytest.raises(ValueError, match="zero-stiffness joints.*arm/missing"):
        arm(zero_stiffness_joints=["arm/missing"])


def test_joint_feedback_recovery_reanchors_holds_with_a_live_imu(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = [1000.0]
    monkeypatch.setattr("time.monotonic", lambda: clock[0])
    source = arm(readings=("joint_state", "imu"))
    source.on_message("joint_state", reading(0.2, -0.2))
    source.on_message("imu", Imu(frame_id="imu"))
    source.command({J1: (0.5, ControlMode.POSITION)})
    for _ in range(4):
        clock[0] += 0.04
        source.on_message("imu", Imu(frame_id="imu"))
    assert not source.ready_for_control()
    source.on_message("joint_state", reading(0.8))
    assert not source.ready_for_control()
    source.on_message("joint_state", reading(0.8, -0.4))
    source.on_message("imu", Imu(frame_id="imu"))
    assert source.ready_for_control()
    assert source.command({})[f"{J1}/position"] == 0.8


def test_motor_commands_keep_positions_and_gains_atomic() -> None:
    declaration = ConnectionConfig(
        source="arm", model=ARM_MODEL, joint_commands={J1: PD_INTERFACES, J2: PD_INTERFACES}
    )
    source = ConnectionSource(declaration, ["motor_command"], ["joint_state"], 1.0)
    values = {
        f"{joint}/{field}": value
        for joint in (J1, J2)
        for field, value in zip(PD_INTERFACES, (0.25, 0.1, 0.2, 20.0, 2.0), strict=True)
    }
    (message,) = source.command_messages(values, 5.0)
    assert message.port == "motor_command"
    assert message.message.q == [0.25, 0.25]
    assert message.message.kp == [20.0, 20.0]
    assert message.message.kd == [2.0, 2.0]
    assert message.message.dq == [0.1, 0.1]
    assert message.message.tau == [0.2, 0.2]
    del values[f"{J2}/kd"]
    with pytest.raises(ValueError):
        source.command_messages(values, 6.0)
    values[f"{J2}/kd"] = -1.0
    with pytest.raises(ValueError, match="below"):
        source.command_messages(values, 7.0)


def test_command_limit_introspection_matches_motor_encoder_before_feedback() -> None:
    declaration = ConnectionConfig(
        source="arm", model=ARM_MODEL, joint_commands={J1: PD_INTERFACES, J2: PD_INTERFACES}
    )
    source = ConnectionSource(declaration, ["motor_command"], ["joint_state"], 1.0)
    effort_limit = source.command_limit(J1, Interface.EFFORT)
    assert (effort_limit.lo, effort_limit.hi) == (-50.0, 50.0)
    assert source.command_limit(J1, Interface.POSITION) == source.position_limit(J1)
    values = {f"{joint}/{field}": 0.0 for joint in (J1, J2) for field in PD_INTERFACES}
    values[f"{J1}/effort"] = 50.0
    assert source.command_messages(values, 1.0)[0].message.tau == [50.0, 0.0]
    values[f"{J1}/effort"] = 50.01
    with pytest.raises(ValueError, match="above"):
        source.command_messages(values, 1.0)
    with pytest.raises(ValueError, match="no declared effort command"):
        source.command_limit("other/joint1", Interface.EFFORT)
    with pytest.raises(ValueError, match="no declared effort command"):
        arm().command_limit(J1, Interface.EFFORT)


def test_winning_motor_targets_stay_together_from_arbitration_through_encoding() -> None:
    config = ConnectionConfig(
        source="arm", model=ARM_MODEL, joint_commands={J1: PD_INTERFACES, J2: PD_INTERFACES}
    )
    source = ConnectionSource(config, ["motor_command"], ["joint_state"], 1.0)
    source.on_message("joint_state", reading(0.1, 0.2))
    first = MotorCommand(position=0.25, velocity=0.1, effort=0.2, stiffness=20, damping=2)
    second = MotorCommand(stiffness=10, damping=1)

    def send(a: MotorCommand, b: MotorCommand) -> MotorCommandArray:
        values = source.command(
            {J2: (b, ControlMode.MOTOR_COMMAND), J1: (a, ControlMode.MOTOR_COMMAND)}
        )
        message = source.command_messages(values, 1.0)[0].message
        assert isinstance(message, MotorCommandArray)
        return message

    msg = send(first, second)
    assert (msg.q, msg.dq, msg.tau) == ([0.25, 0.2], [0.1, 0], [0.2, 0])
    assert (msg.kp, msg.kd) == ([20, 10], [2, 1])
    assert source.command_messages(source.command({}), 2.0) == []
    with pytest.raises(ValueError, match="complete"):
        source.command({J1: (first, ControlMode.MOTOR_COMMAND)})
    with pytest.raises(ValueError, match="gains"):
        send(first, MotorCommand(position=0.3))
    with pytest.raises(ValueError):
        send(first, MotorCommand(position=float("nan"), stiffness=20, damping=1))
