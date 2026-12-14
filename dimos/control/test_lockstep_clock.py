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

"""The lockstep clock: one command per robot reading, stamped with the robot's time."""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
import threading
from typing import Any

import pytest

from dimos.control._control_test_helpers import LocalTransport, Recorder, fake_arm_model
from dimos.control.components import make_joints
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import ControlCoordinator
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.control.tick_loop import TickLoop
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.testing.waiting import wait_until

JOINTS = make_joints("arm", 1)
#: One robot step, seconds of the robot's clock.
STEP_S = 0.04
#: Long enough to be sure the tick loop has looked at a reading and sent nothing.
QUIET_S = 0.1


class _Stepper(BaseControlTask):
    """Commands one step per tick while it has steps, and records each tick's time."""

    _name = "stepper"

    def __init__(self) -> None:
        self.steps = 0
        self.times: list[float] = []

    def claim(self) -> ResourceClaim:
        return ResourceClaim(joints=frozenset(JOINTS), priority=10)

    def is_active(self) -> bool:
        return self.steps > 0

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        if self.steps <= 0:
            return None
        self.steps -= 1
        self.times.append(state.t_now)
        return JointCommandOutput(
            joint_names=JOINTS, positions=[0.1 * len(self.times)], mode=ControlMode.POSITION
        )

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        pass


@dataclass
class _Rig:
    loop: TickLoop
    arm: ConnectionSource
    task: _Stepper
    sent: list[dict[str, float]]
    published: threading.Event

    def robot_reads(self, step: int) -> None:
        self.arm.on_message(
            "joint_state", JointState(name=JOINTS, position=[0.0], ts=1.0 + STEP_S * step)
        )


def _arm() -> ConnectionSource:
    return ConnectionSource(
        ConnectionConfig(
            source="arm",
            model=fake_arm_model(tuple(JOINTS)),
            joint_commands={JOINTS[0]: (Interface.POSITION,)},
        ),
        commands=["position_command"],
        readings=["joint_state"],
        reading_timeout_s=float("inf"),
    )


@pytest.fixture
def rig() -> Iterator[_Rig]:
    arm = _arm()
    sent: list[dict[str, float]] = []
    published = threading.Event()
    task = _Stepper()
    loop = TickLoop(
        tick_rate=1.0 / STEP_S,
        hardware_lock=threading.Lock(),
        tasks={task.name: task},
        task_lock=threading.Lock(),
        joint_to_hardware=dict.fromkeys(JOINTS, "arm"),
        publish_callback=lambda _state: published.set(),
        connections={"arm": arm},
        connection_command_callback=lambda _name, command: sent.append(command),
        clock="lockstep",
    )
    loop.start()
    yield _Rig(loop, arm, task, sent, published)
    loop.stop()


def test_lockstep_sends_one_command_per_reading_and_none_while_idle(rig: _Rig) -> None:
    rig.robot_reads(0)
    # Idle: the reading is published but nothing is written, so a simulator would not step.
    assert rig.published.wait(timeout=2.0)
    assert rig.sent == []

    rig.task.steps = 3
    rig.loop.poke()
    wait_until(lambda: len(rig.sent) == 1, timeout=2.0, interval=0.005)

    rig.robot_reads(1)
    wait_until(lambda: len(rig.sent) == 2, timeout=2.0, interval=0.005)
    rig.robot_reads(2)
    wait_until(lambda: len(rig.sent) == 3, timeout=2.0, interval=0.005)
    rig.robot_reads(3)
    wait_until(lambda: rig.loop.now() == pytest.approx(1.12), timeout=2.0, interval=0.005)

    assert len(rig.sent) == 3  # each reading spent once, and the task is done
    assert rig.task.times == pytest.approx([1.0, 1.04, 1.08])  # the robot's clock


def test_a_spent_reading_waits_for_the_robots_next_one(rig: _Rig) -> None:
    rig.task.steps = 2
    rig.robot_reads(0)
    wait_until(lambda: len(rig.sent) == 1, timeout=2.0, interval=0.005)

    rig.loop.poke()  # a task command, but the reading is spent: no second step on it
    rig.robot_reads(1)
    wait_until(lambda: len(rig.sent) == 2, timeout=2.0, interval=0.005)

    assert rig.task.times == pytest.approx([1.0, 1.04])


class _LockstepArm(ControlCoordinator):
    arm_position_command: Out[JointState]
    arm_joint_state: In[JointState]


@pytest.fixture
def stepped_arm() -> Iterator[tuple[ControlCoordinator, LocalTransport, list[tuple[str, Any]]]]:
    """A lockstep coordinator over a simulated arm that steps once per command."""
    coordinator = _LockstepArm(
        tick_rate=1.0 / STEP_S,
        clock="lockstep",
        publish_joint_state=False,
        connections=[
            ConnectionConfig(
                source="arm",
                model=fake_arm_model(("joint1",)),
                joint_commands={"joint1": (Interface.POSITION,)},
            )
        ],
        tasks=[joint_trajectory_task(JOINTS)],
    )
    readings = LocalTransport()
    sent: list[tuple[str, Any]] = []
    commands = Recorder("arm_position_command", sent)
    step = {"count": 0}

    def simulate(command: JointState) -> None:
        """The simulator: each command moves the joint there and reports one step later."""
        step["count"] += 1
        readings.publish(
            JointState(
                name=JOINTS, position=list(command.position), ts=1.0 + STEP_S * step["count"]
            )
        )

    commands.subscribe(simulate)
    stream = LocalTransport()
    coordinator.set_transport("arm_joint_state", readings)  # type: ignore[arg-type]
    coordinator.set_transport("arm_position_command", commands)  # type: ignore[arg-type]
    coordinator.set_transport("joint_command", stream)  # type: ignore[arg-type]
    coordinator.start()
    readings.publish(JointState(name=JOINTS, position=[0.0], ts=1.0))
    yield coordinator, stream, sent
    coordinator.stop()


def test_a_streamed_command_times_out_on_the_robots_clock(
    stepped_arm: tuple[ControlCoordinator, LocalTransport, list[tuple[str, Any]]],
) -> None:
    """A guarded joint stream lasts 0.4 s of the robot's clock past its last message: ten
    steps of a joint far from its target, not until the joint arrives."""
    coordinator, stream, sent = stepped_arm
    wait_until(lambda: coordinator.get_joint_positions() != {}, timeout=2.0, interval=0.005)

    stream.publish(JointState(name=JOINTS, position=[3.0], frame_id="dimos/guarded-joint"))
    wait_until(lambda: not coordinator.get_active_tasks(), timeout=5.0, interval=0.005)

    commanded = [message.position[0] for _port, message in sent]
    assert 9 <= len(commanded) <= 11
    assert commanded[-1] < 1.0  # stopped far short of the target, at the joint's speed limit
