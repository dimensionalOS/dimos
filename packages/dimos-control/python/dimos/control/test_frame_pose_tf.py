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

"""The coordinator publishes tasks' measured frame poses on tf."""

from __future__ import annotations

import threading
from unittest.mock import MagicMock

import pytest
from pytest_mock import MockerFixture

from dimos.control._control_test_helpers import fake_arm_model
from dimos.control.components import make_joints
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.keys import Interface
from dimos.control.coordinator import ControlCoordinator
from dimos.control.task import BaseControlTask, CoordinatorState, ResourceClaim
from dimos.control.tick_loop import TickLoop
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage

JOINTS = make_joints("arm", 2)


class _TfCoordinator(ControlCoordinator):
    tf: Out[TFMessage]


class _PoseTask(BaseControlTask):
    """Reports link_tcp at x = the first measured joint, like FK would."""

    _name = "ik"

    def claim(self) -> ResourceClaim:
        return ResourceClaim(joints=frozenset())

    def is_active(self) -> bool:
        return False

    def compute(self, state: CoordinatorState) -> None:
        return None

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        pass

    def measured_frame_poses(self, state: CoordinatorState) -> dict[str, PoseStamped]:
        x = state.joints.get_position(JOINTS[0])
        return {"link_tcp": PoseStamped(frame_id="link_base", position=(x, 0.0, 0.5))}


def test_measured_frame_poses_are_published_as_world_tf_at_a_limited_rate(
    mocker: MockerFixture,
) -> None:
    arm = ConnectionSource(
        ConnectionConfig(
            source="arm",
            model=fake_arm_model(("joint1", "joint2")),
            joint_commands={"joint1": (Interface.POSITION,), "joint2": (Interface.POSITION,)},
        ),
        commands=["position_command"],
        readings=["joint_state"],
        reading_timeout_s=1.0,
    )
    arm.on_message(
        "joint_state",
        JointState(name=JOINTS, position=[0.25, 0.5], velocity=[0.0, 0.0], effort=[0.0, 0.0]),
    )
    joint_states = MagicMock()
    published: list[TFMessage] = []
    loop = TickLoop(
        tick_rate=100.0,
        hardware_lock=threading.Lock(),
        tasks={"ik": _PoseTask()},
        task_lock=threading.Lock(),
        joint_to_hardware=dict.fromkeys(JOINTS, "arm"),
        publish_callback=joint_states,
        connections={"arm": arm},
        publish_tf_callback=published.append,
    )
    clock = mocker.patch("dimos.control.tick_loop.time.perf_counter")
    for now in (0.0, 0.005, 0.01, 0.02, 0.03):
        clock.return_value = now
        loop._tick()  # all within one 30 Hz period

    (message,) = published
    (transform,) = message.transforms
    assert (transform.frame_id, transform.child_frame_id) == ("world", "link_tcp")
    assert transform.translation.to_numpy().tolist() == [0.25, 0.0, 0.5]
    assert transform.ts == joint_states.call_args_list[0].args[0].ts

    clock.return_value = 1.0 / 30.0
    loop._tick()
    assert len(published) == 2

    clock.return_value = 0.04
    loop._tick()
    assert len(published) == 2


def test_only_coordinators_declaring_tf_can_publish_frame_poses() -> None:
    plain = ControlCoordinator(publish_frame_poses=True)
    with_tf = _TfCoordinator(publish_frame_poses=True)
    try:
        with pytest.raises(ValueError, match="add `tf: Out\\[TFMessage\\]`"):
            plain._frame_pose_port()
        assert with_tf._frame_pose_port() is with_tf.tf
        assert "tf" not in plain.outputs
    finally:
        plain.stop()
        with_tf.stop()
