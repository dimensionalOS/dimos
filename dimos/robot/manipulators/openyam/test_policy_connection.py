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

"""Connection-owned policy routing without opening CAN."""

from collections.abc import Iterator
from threading import Event
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.control import connection_source, coordinator as control_coordinator, tick_loop
from dimos.control._control_test_helpers import LocalTransport
from dimos.control.mit.arm import ArmReading
from dimos.control.policy_tracker import (
    ArmSample,
    JointGoal,
    PolicyTracker,
    PolicyTrackerConfig,
    PoseGoal,
    PositionGoal,
)
from dimos.control.tasks import pose_target_ik
from dimos.control.tasks.operator_hold_task.operator_hold_task import (
    OperatorHoldTask,
    operator_hold_task,
)
from dimos.control.tick_loop import TickLoop
from dimos.core.global_config import global_config
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.damiao.damiao_blueprint import DamiaoTeleopCoordinator
from dimos.robot.manipulators.openyam.blueprints.teleop import openyam_quest_tasks
from dimos.robot.manipulators.openyam.connection import OpenYamConnection, OpenYamPolicyArm
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS
from dimos.teleop.webxr.controller_types import Buttons
from dimos.utils.testing.waiting import wait_until


def _tcp(q):
    """A recognisable stand-in for the arm's forward kinematics."""
    return (q[0], q[1], q[2], 1.0, 0.0, 0.0, 0.0)


@pytest.fixture
def connection(mocker, request):
    # 0.2 s keeps the write window open past a reference; the deployed default is 0.1 s.
    module = OpenYamConnection(can_port="fake", deadman_timeout_s=getattr(request, "param", 0.2))
    module._bounds = ((-2.0, 2.0),) * 6
    module._tcp_pose = _tcp
    module._sample = ArmSample(time.monotonic(), (0.0,) * 6, (0.0,) * 6)
    module._arm = mocker.Mock(spec=OpenYamPolicyArm)
    module._tracker = mocker.Mock(spec=PolicyTracker)
    module._connected = True
    mocker.patch.object(module, "_note_command_locked")
    try:
        yield module
    finally:
        module.stop()


def _controlled_ingress_clock(
    mocker: MockerFixture, connection: OpenYamConnection
) -> SimpleNamespace:
    """Drive reference expiry explicitly, independently of worker scheduling."""
    clock = SimpleNamespace(wall=time.time(), mono=time.monotonic(), input_offset=0.0)
    mocker.patch(
        "dimos.robot.manipulators.openyam.connection.time",
        SimpleNamespace(time=lambda: clock.wall, monotonic=lambda: clock.mono),
    )
    # Keep command accounting, but don't let a real event-loop timer race the fake clock.
    mocker.patch.object(connection, "_arm_deadman")
    return clock


def _joints(q=0.1):
    return {f"yam/{name}/position": q for name in OPENYAM_ARM_JOINTS}


def _pose(
    *,
    ts: float | None = None,
    frame: str = "base",
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
) -> PoseStamped:
    return PoseStamped(
        ts=time.time() if ts is None else ts,
        frame_id=frame,
        position=(0.1, 0.2, 0.3),
        orientation=orientation,
    )


@pytest.mark.parametrize("priority, preferred", [("ee", PoseGoal), ("joint", JointGoal)])
def test_priority_and_fallback(mocker, connection, priority, preferred):
    clock = _controlled_ingress_clock(mocker, connection)

    def advance():
        clock.wall += 0.01
        clock.mono += 0.01

    connection.config.priority = priority
    connection.write(_joints())
    joint = connection._selected
    assert isinstance(joint, JointGoal)
    advance()
    connection._on_ee_pose(_pose(ts=clock.wall))
    assert isinstance(connection._selected, preferred)
    advance()
    connection.write(_joints(0.2))
    assert isinstance(connection._selected, preferred)
    if priority == "ee":
        now = connection._ee_goal.deadline
        assert now < connection._joint_goal.deadline
    else:
        # Make EE the most recent stream so it remains fresh after joint expiry.
        advance()
        connection._on_ee_pose(_pose(ts=clock.wall))
        now = connection._joint_goal.deadline
        assert now < connection._ee_goal.deadline
    connection._select_policy_locked(now)
    # Either way the actor keeps an EE goal: the other stream's pose, or the
    # joint reference that outlived the EE stream, as the pose it holds.
    assert isinstance(connection._selected, PoseGoal)
    if priority == "ee":
        held = connection._joint_goal
        assert connection._selected.target == _tcp(held.target)
        assert connection._selected.issued_at == held.issued_at
        assert connection._selected.deadline == held.deadline
    else:
        assert connection._selected.target == connection._ee_goal.target
    assert connection._selected.session != joint.session
    assert connection._selected.history_session == joint.history_session


def test_position_mode_keeps_anchor_orientation_and_rejects_stale_or_invalid_pose(connection):
    connection.config.ee_mode = "position"
    connection._on_ee_pose(_pose(ts=time.time() - 1.0))
    connection._on_ee_pose(_pose(frame="world"))
    connection._on_ee_pose(_pose(orientation=(0.0, 0.0, 0.0, 2.0)))
    assert connection._selected is None
    connection._on_ee_pose(_pose())
    assert isinstance(connection._selected, PositionGoal)
    connection._on_ee_pose(_pose(orientation=(0.0, 0.0, 1.0, 0.0)))
    assert connection._selected.target[3:] == (1.0, 0.0, 0.0, 0.0)


def test_jaw_never_renews_policy_and_partial_arm_is_not_accepted(connection):
    key = next(iter(_joints()))
    connection.write({key: 0.5, "yam/joint7/position": 0.03})
    connection._arm.command_jaw.assert_called_once_with(0.03)
    assert connection._selected is None
    connection.write(_joints())
    selected = connection._selected
    connection.write({"yam/joint7/position": 0.04})
    assert connection._selected is selected
    connection._arm.submit_policy.assert_not_called()


def test_blocked_actor_cannot_write_after_ee_takeover(connection, mocker):
    clock = _controlled_ingress_clock(mocker, connection)
    # The fixture stamps feedback on the real clock; restamp it on the controlled one.
    connection._sample = ArmSample(clock.mono, (0.0,) * 6, (0.0,) * 6)
    entered, proceed, finished = Event(), Event(), Event()
    inputs = []

    def actor(obs):
        inputs.append(obs.copy())
        entered.set()
        assert proceed.wait(1.0)
        return np.zeros((1, 6), dtype=np.float32)

    def submit(goal, sample, action):
        accepted = connection._submit_policy(goal, sample, action)
        if isinstance(goal, PoseGoal):
            finished.set()
        return accepted

    connection._tracker = PolicyTracker(
        PolicyTrackerConfig(
            6,
            16,
            0.020,
            connection._bounds,
            lambda q: (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
            "unused",
        ),
        connection._prepare_policy,
        submit,
        connection._policy_failed,
        actor=actor,
    )
    try:
        connection.write(_joints())
        assert entered.wait(1.0)
        connection._on_ee_pose(_pose(ts=clock.wall))
        assert isinstance(connection._selected, PoseGoal)
        proceed.set()
        assert finished.wait(1.0)
        assert [obs[0, -1] for obs in inputs] == [2.0, 0.0]
        connection._arm.submit_policy.assert_called_once_with((0.0,) * 6)
        np.testing.assert_array_equal(inputs[0][0, -14:-7], [0, 0, 0, 1, 0, 0, 0])
    finally:
        proceed.set()


def test_policy_hold_uses_only_last_submitted_goal_and_cannot_extend_watchdog(connection, mocker):
    clock = _controlled_ingress_clock(mocker, connection)
    # The fixture stamps feedback on the real clock; restamp it on the controlled one.
    connection._sample = ArmSample(clock.mono, (0.0,) * 6, (0.0,) * 6)
    connection.write(_joints(0.1))
    first, sample = connection._selected, connection._sample
    assert connection._submit_policy(first, sample, (0.0,) * 6)
    cutoff = connection._policy_write_until
    connection.write(_joints(0.2))
    last = connection._selected
    clock.mono = last.deadline
    connection._select_policy_locked(clock.mono)
    held = connection._selected
    assert held.session == first.session
    assert held.target == first.target
    assert held.deadline == cutoff
    # Feedback keeps arriving during the hold; an idle write must not renew the cutoff.
    sample = connection._sample = ArmSample(clock.mono, (0.0,) * 6, (0.0,) * 6)
    assert connection._submit_policy(held, sample, (0.0,) * 6)
    assert connection._policy_write_until == cutoff
    connection._select_policy_locked(cutoff)
    assert connection._selected is None
    connection._arm.hold.assert_called_once()
    assert not connection._submit_policy(held, sample, (0.0,) * 6)


@pytest.fixture
def stepped_policy(connection, mocker):
    clock = _controlled_ingress_clock(mocker, connection)
    inputs = []

    def actor(obs):
        inputs.append(obs[0].copy())
        return np.full((1, 6), len(inputs) / 100, dtype=np.float32)

    tracker = PolicyTracker(
        PolicyTrackerConfig(
            6, 16, 0.020, connection._bounds, lambda _: (0, 0, 0, 1, 0, 0, 0), "unused"
        ),
        connection._prepare_policy,
        connection._submit_policy,
        connection._policy_failed,
        actor=actor,
    )
    mocker.patch.object(tracker, "offer")  # Drive the real inference step deterministically.
    connection._tracker = tracker

    def step():
        connection._sample = ArmSample(clock.mono, (0.125,) * 6, (0.0,) * 6)
        tracker._step(connection._selected)

    return clock, inputs, step


def _assert_history(inputs, modes, valid_counts, previous):
    np.testing.assert_array_equal([obs[-1] for obs in inputs], modes)
    history = np.stack([obs[:-14].reshape(16, 19) for obs in inputs])
    for rows, count, prev_q in zip(history, valid_counts, previous, strict=True):
        np.testing.assert_array_equal(rows[:, -1], [0] * (16 - count) + [1] * count)
        np.testing.assert_allclose(rows[-1, 12:18], [prev_q] * 6)


def test_mode_changes_keep_actor_history(connection, stepped_policy):
    clock, inputs, step = stepped_policy
    connection.write(_joints())
    step()
    connection._on_ee_pose(_pose(ts=clock.wall))
    step()
    clock.mono = connection._selected.deadline
    connection.write(_joints())  # The hold that outlives the EE stream stays an EE goal.
    step()
    clock.wall += 0.02
    clock.mono += 0.02
    connection.write(_joints(0.2))  # A joint reference that moves is a joint goal.
    step()
    clock.wall += 0.02
    clock.mono += 0.02
    connection._on_ee_pose(_pose(ts=clock.wall))
    step()
    connection.config.ee_mode = "position"
    clock.wall += 0.02
    clock.mono += 0.02
    connection._on_ee_pose(_pose(ts=clock.wall))
    step()
    _assert_history(
        inputs, [2, 0, 0, 2, 0, 1], [1, 2, 3, 4, 5, 6], [0.125, 0.01, 0.02, 0.03, 0.04, 0.05]
    )


@pytest.mark.parametrize("resume", ["joint", "ee"])
def test_idle_resume_keeps_actor_history(connection, stepped_policy, resume):
    clock, inputs, step = stepped_policy
    connection.write(_joints())
    step()
    clock.mono = connection._selected.deadline
    connection._select_policy_locked(clock.mono)
    idle = connection._idle_goal
    assert idle is not None
    step()
    assert connection._policy_write_until == idle.deadline
    assert connection._last_submitted.target == idle.target
    # Prepare another idle tick, then let a live reference arrive before it submits.
    pending_sample = connection._prepare_policy(idle)
    assert pending_sample is not None
    last = connection._last_submitted
    if resume == "joint":
        connection.write(_joints(0.2))
    else:
        connection._on_ee_pose(_pose(ts=clock.wall))
    assert not connection._submit_policy(idle, pending_sample, (0.3,) * 6)
    assert connection._policy_write_until == idle.deadline
    assert connection._last_submitted is last
    assert connection._arm.submit_policy.call_count == 2
    step()
    _assert_history(inputs, [2, 2, 2 if resume == "joint" else 0], [1, 2, 3], [0.125, 0.01, 0.02])


@pytest.mark.parametrize("stop", ["halt", "deadline", "policy_failure"])
def test_policy_revocation_resets_actor_history(connection, stepped_policy, stop):
    clock, inputs, step = stepped_policy
    connection.write(_joints())
    step()
    connection.write(_joints())
    step()
    if stop == "halt":
        connection.halt()
    elif stop == "deadline":
        clock.mono = connection._policy_write_until
        assert connection._expire_write_locked(clock.mono)
    else:
        connection._policy_failed(connection._selected)
    connection._arm.hold.assert_called_once()
    connection.write(_joints())
    step()
    _assert_history(inputs, [2, 2, 2], [1, 2, 1], [0.125, 0.01, 0.125])


def _run(connection, stepped_policy, ticks, *, hold=0.1, ee=False):
    """Advance 10 ms a tick: feedback, the coordinator's joint reference, one inference."""
    clock, _, step = stepped_policy
    for _ in range(ticks):
        clock.wall += 0.01
        clock.mono += 0.01
        connection._select_policy_locked(clock.mono)
        if hold is not None:
            connection.write(_joints(hold))
        if ee:
            connection._on_ee_pose(_pose(ts=clock.wall))
        if connection._selected is not None:
            step()


_BOTH_DEADMEN = pytest.mark.parametrize("connection", [0.1, 0.2], indirect=True)


@_BOTH_DEADMEN
def test_joint_hold_after_ee_stays_an_ee_goal(connection, stepped_policy):
    _, inputs, _ = stepped_policy
    _run(connection, stepped_policy, 5, ee=True)
    engaged = connection._selected
    assert isinstance(engaged, PoseGoal)
    assert engaged.target[:3] == (0.1, 0.2, 0.3)

    # The hand lets go: no more poses, the same joint hold keeps arriving.
    _run(connection, stepped_policy, 8)
    assert connection._selected.target == engaged.target
    _run(connection, stepped_policy, 3)  # The last pose is 100 ms old: the hold takes over.
    held, selected = connection._joint_goal, connection._selected
    assert connection._ee_goal is None
    assert isinstance(selected, PoseGoal)
    assert selected.target == _tcp((0.1,) * 6)
    assert (selected.issued_at, selected.deadline) == (held.issued_at, held.deadline)
    assert selected.session != engaged.session
    assert selected.history_session == engaged.history_session
    assert connection._hold == ((0.1,) * 6, _tcp((0.1,) * 6))
    # The hold renews the write window exactly as a joint goal does.
    assert connection._policy_write_until == held.issued_at + connection.config.deadman_timeout_s

    _run(connection, stepped_policy, 30)
    assert connection._selected.session == selected.session
    assert connection._selected.issued_at == connection._joint_goal.issued_at
    connection._arm.hold.assert_not_called()
    # One inference a tick, all in pose mode, on one unbroken history.
    _assert_history(
        inputs, [0] * 46, [*range(1, 17), *[16] * 30], [0.125, *(i / 100 for i in range(1, 46))]
    )

    # Gripping again resumes EE control on the same history.
    _run(connection, stepped_policy, 1, ee=True)
    assert connection._hold is None
    assert connection._selected.target[:3] == (0.1, 0.2, 0.3)
    assert connection._selected.history_session == engaged.history_session
    assert inputs[-1][-1] == 0


@_BOTH_DEADMEN
def test_joint_move_after_ee_hold_is_a_joint_goal(connection, stepped_policy):
    _, inputs, _ = stepped_policy
    _run(connection, stepped_policy, 5, ee=True)
    history = connection._selected.history_session
    _run(connection, stepped_policy, 12)
    assert isinstance(connection._selected, PoseGoal)
    # Encoder-sized noise is still the same hold, at the same pose.
    _run(connection, stepped_policy, 1, hold=0.1004)
    assert isinstance(connection._selected, PoseGoal)
    assert connection._selected.target == _tcp((0.1,) * 6)
    assert connection._selected.issued_at == connection._joint_goal.issued_at

    _run(connection, stepped_policy, 1, hold=0.11)
    moved = connection._selected
    assert isinstance(moved, JointGoal)
    assert moved.target == (0.11,) * 6
    assert moved.history_session == history
    assert connection._hold is None
    # Coming back to the held posture is still a joint command.
    _run(connection, stepped_policy, 3)
    assert isinstance(connection._selected, JointGoal)
    assert connection._selected.session == moved.session
    connection._arm.hold.assert_not_called()
    assert [obs[-1] for obs in inputs[-4:]] == [2, 2, 2, 2]


@_BOTH_DEADMEN
def test_joint_only_references_stay_joint_goals(connection, stepped_policy):
    clock, inputs, _ = stepped_policy
    _run(connection, stepped_policy, 30)
    assert isinstance(connection._selected, JointGoal)
    assert connection._hold is None
    assert {obs[-1] for obs in inputs} == {2}
    # Without a reference the arm is halted when the write window ends.
    cutoff = connection._policy_write_until
    _run(connection, stepped_policy, 25, hold=None)
    assert clock.mono > cutoff
    assert connection._selected is None
    connection._arm.hold.assert_called_once()


@_BOTH_DEADMEN
def test_joint_priority_never_holds_as_ee(connection, stepped_policy):
    connection.config.priority = "joint"
    _run(connection, stepped_policy, 5, ee=True)
    assert isinstance(connection._selected, JointGoal)
    _run(connection, stepped_policy, 15)
    assert isinstance(connection._selected, JointGoal)
    assert connection._hold is None
    connection._arm.hold.assert_not_called()


@_BOTH_DEADMEN
def test_position_mode_hold_stays_a_position_goal(connection, stepped_policy):
    _, inputs, _ = stepped_policy
    connection.config.ee_mode = "position"
    _run(connection, stepped_policy, 5, ee=True)
    anchor = connection._selected
    assert isinstance(anchor, PositionGoal)
    _run(connection, stepped_policy, 12)
    held = connection._selected
    assert isinstance(held, PositionGoal)
    assert held.target == (*_tcp((0.1,) * 6)[:3], *anchor.target[3:])
    assert held.history_session == anchor.history_session
    connection._arm.hold.assert_not_called()
    assert {obs[-1] for obs in inputs} == {1}


@_BOTH_DEADMEN
@pytest.mark.parametrize(
    "hold, tcp, kept",
    [
        # The arm (0.125 on every joint) stands on the hold, 3 mm and 2 degrees from the target.
        (0.125, (0.1, 0.2, 0.303, 0.99985, 0.0, 0.0, 0.01745), True),
        # A settling arm is a little off the hold and still on it.
        (0.129, (0.1, 0.2, 0.303, 0.99985, 0.0, 0.0, 0.01745), True),
        # The hold is not where the arm is: the arm has to go back to it.
        (0.131, (0.1, 0.2, 0.303, 0.99985, 0.0, 0.0, 0.01745), False),
        (0.1, (0.1, 0.2, 0.303, 0.99985, 0.0, 0.0, 0.01745), False),
        # The target is further than the actor's standing offset: a move was pending.
        (0.125, (0.1, 0.2, 0.31, 1.0, 0.0, 0.0, 0.0), False),
        (0.125, (0.1, 0.2, 0.3, 0.99619, 0.0, 0.0, 0.08716), False),
    ],
)
def test_hold_keeps_the_ee_target_the_arm_already_stands_on(
    connection, stepped_policy, hold, tcp, kept
):
    _, inputs, _ = stepped_policy
    connection._tcp_pose = lambda q: tcp
    _run(connection, stepped_policy, 5, hold=hold, ee=True)
    engaged = connection._selected
    _run(connection, stepped_policy, 12, hold=hold)
    held = connection._selected
    assert isinstance(held, PoseGoal)
    assert connection._ee_goal is None
    assert held.target == (engaged.target if kept else tcp)
    # Either way it is the coordinator's hold that keeps it alive.
    assert (held.issued_at, held.deadline) == (
        connection._joint_goal.issued_at,
        connection._joint_goal.deadline,
    )
    assert held.history_session == engaged.history_session
    connection._arm.hold.assert_not_called()
    assert {obs[-1] for obs in inputs} == {0}
    # The pose is settled once for the whole hold.
    connection._tcp_pose = lambda q: (0.5, 0.5, 0.5, 1.0, 0.0, 0.0, 0.0)
    _run(connection, stepped_policy, 5, hold=hold)
    assert connection._selected.target == held.target
    # A joint reference that moves away is still a joint command.
    _run(connection, stepped_policy, 1, hold=hold + 0.01)
    assert isinstance(connection._selected, JointGoal)


@_BOTH_DEADMEN
def test_position_mode_hold_keeps_the_position_the_arm_stands_on(connection, stepped_policy):
    connection.config.ee_mode = "position"
    connection._tcp_pose = lambda q: (0.1, 0.2, 0.303, 0.0, 1.0, 0.0, 0.0)
    _run(connection, stepped_policy, 5, hold=0.125, ee=True)
    anchor = connection._selected
    assert isinstance(anchor, PositionGoal)
    _run(connection, stepped_policy, 12, hold=0.125)
    # Only the position counts: the orientation is the grip anchor, not a target.
    assert isinstance(connection._selected, PositionGoal)
    assert connection._selected.target == anchor.target


@_BOTH_DEADMEN
def test_ee_hold_is_halted_when_the_joint_reference_stops(connection, stepped_policy):
    clock, _, _ = stepped_policy
    deadman = connection.config.deadman_timeout_s
    _run(connection, stepped_policy, 5, ee=True)
    _run(connection, stepped_policy, 20)
    last = connection._joint_goal
    assert isinstance(connection._selected, PoseGoal)
    assert connection._policy_write_until == last.issued_at + deadman

    # The coordinator goes quiet: nothing may extend the window of its last reference.
    _run(connection, stepped_policy, round(deadman / 0.01) - 2, hold=None)
    connection._arm.hold.assert_not_called()
    assert connection._policy_write_until == last.issued_at + deadman
    _run(connection, stepped_policy, 3, hold=None)
    assert clock.mono - 0.02 < last.issued_at + deadman <= clock.mono
    connection._arm.hold.assert_called_once()
    assert connection._selected is None
    assert connection._hold is None
    assert connection._policy_write_until is None
    # A late reference starts over as a plain joint goal.
    _run(connection, stepped_policy, 1)
    assert isinstance(connection._selected, JointGoal)


@_BOTH_DEADMEN
def test_ee_stream_ending_without_a_fresh_joint_reference_halts(connection, stepped_policy):
    clock, _, _ = stepped_policy
    _run(connection, stepped_policy, 5, hold=None, ee=True)
    cutoff = connection._policy_write_until
    _run(connection, stepped_policy, 25, hold=None)
    assert clock.mono > cutoff
    assert connection._selected is None
    connection._arm.hold.assert_called_once()


@pytest.mark.parametrize("connection", [0.1], indirect=True)
def test_handover_moves_the_write_window_once(connection, stepped_policy):
    clock, _, _ = stepped_policy
    _run(connection, stepped_policy, 5, ee=True)
    ee = connection._selected
    assert connection._policy_write_until == ee.deadline
    # The actor stalls from here on: references keep arriving, nothing is written.
    writes = connection._arm.submit_policy.call_count

    def tick():
        clock.wall += 0.01
        clock.mono += 0.01
        connection._select_policy_locked(clock.mono)
        connection.write(_joints())

    for _ in range(12):
        before = connection._joint_goal
        tick()
        if connection._hold is not None:
            break
    # The window moved to the joint reference that was fresh when the EE goal ended.
    assert ee.deadline <= clock.mono < ee.deadline + 0.01
    assert connection._policy_write_until == before.issued_at + 0.1
    assert isinstance(connection._selected, PoseGoal)
    connection._arm.hold.assert_not_called()
    # Later references do not move it again: without a write the arm is halted there.
    cutoff = connection._policy_write_until
    while clock.mono + 0.015 < cutoff:
        tick()
        assert connection._policy_write_until == cutoff
    connection._arm.hold.assert_not_called()
    tick()
    tick()
    assert cutoff <= clock.mono < cutoff + 0.02
    connection._arm.hold.assert_called_once()
    assert connection._arm.submit_policy.call_count == writes


@pytest.mark.parametrize("connection", [0.1], indirect=True)
def test_stalled_actor_under_live_references_is_halted(connection, stepped_policy):
    clock, _, _ = stepped_policy
    _run(connection, stepped_policy, 5, ee=True)
    cutoff = connection._policy_write_until
    # Both streams stay fresh but the actor writes nothing: no hand-over applies.
    for _ in range(12):
        clock.wall += 0.01
        clock.mono += 0.01
        connection._select_policy_locked(clock.mono)
        connection.write(_joints())
        connection._on_ee_pose(_pose(ts=clock.wall))
    assert clock.mono > cutoff
    connection._arm.hold.assert_called_once()
    assert connection._hold is None


def test_feedback_failure_revokes_policy(connection, stepped_policy):
    _, _, step = stepped_policy
    connection.write(_joints())
    step()
    selected, sample = connection._selected, connection._sample
    connection._arm.read.side_effect = RuntimeError("feedback lost")
    with connection._hardware_lock, pytest.raises(RuntimeError, match="feedback lost"):
        connection._read_state()
    assert connection._selected is None
    assert connection._policy_write_until is None
    assert not connection._submit_policy(selected, sample, (0.3,) * 6)
    connection._arm.disable.assert_called_once()


def test_policy_and_jaw_writes_are_independent_at_native_sdk_boundary(mocker):
    arm = OpenYamPolicyArm(OpenYamConnection.robot, ["fake"])
    arm._active = True
    arm._native = mocker.Mock()
    arm._arms["arm"] = motors = mocker.Mock()
    (jaw,) = arm.robot.grippers
    arm._grippers[jaw.name] = gripper = mocker.Mock()
    arm._travel[jaw.joint] = (0.06, 0.01)
    arm.command_jaw(0.035)
    assert gripper.set_opening.call_args.args[0] == pytest.approx(0.5)
    motors.mit_control.assert_not_called()

    action = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
    arm.submit_policy(action)
    rows = motors.mit_control.call_args.args[0]
    np.testing.assert_array_equal(rows[:, 0], [50, 60, 50, 25, 15, 10])
    np.testing.assert_array_equal(rows[:, 1], [3, 4, 3, 2, 1, 0.8])
    np.testing.assert_array_equal(rows[:, 2], action)
    np.testing.assert_array_equal(rows[:, 3:], np.zeros((6, 2)))
    assert gripper.set_opening.call_count == 1


@pytest.fixture
def started_connection(tmp_path, mocker, request):
    names = (*OPENYAM_ARM_JOINTS, "joint7")
    model = tmp_path / "arm.urdf"
    model.write_text(
        '<robot name="test"><link name="base"/>'
        + "".join(
            f'<link name="link{i}"/>'
            f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
            f'<child link="link{i}"/><axis xyz="0 0 1"/>'
            '<limit lower="-1" upper="1" effort="1" velocity="1"/></joint>'
            for i, (name, parent) in enumerate(
                zip(names, ("base", *(f"link{j}" for j in range(6))), strict=True)
            )
        )
        + "</robot>"
    )
    connection = OpenYamConnection(
        can_port="fake",
        source="arm",
        model=RobotModel.from_file(model).with_fixed_frame("arm_tcp", "link5"),
        calibration="off",
        deadman_timeout_s=getattr(request, "param", 0.2),
    )
    arm = mocker.Mock(spec=OpenYamPolicyArm)
    arm.read.return_value = ArmReading([0.0] * 7, [0.0] * 7, [0.0] * 7)
    mocker.patch.object(connection, "_make_arm", return_value=arm)
    mocker.patch("dimos.control.calibration.arm_files.model_sha256", return_value="test")
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.start")
    mocker.patch("dimos.protocol.rpc.zenohrpc.ZenohRPC.serve_module_rpc")
    modes = []

    def actor(obs):
        modes.append(obs[0, -1])
        return np.full((1, 6), 0.01 if modes[-1] == 2 else 0.02, dtype=np.float32)

    mocker.patch("dimos.control.policy_tracker.load_actor", return_value=actor)
    joint, ee, feedback = LocalTransport(), LocalTransport(), LocalTransport()
    connection.set_transport("position_command", joint)
    connection.set_transport("ee_pose_command", ee)
    connection.set_transport("joint_state", feedback)
    try:
        connection.start()
        yield connection, arm, modes, joint, ee, feedback
    finally:
        connection.stop()
    arm.disable.assert_called_once()


def test_default_connection_accepts_both_typed_streams(started_connection, mocker):
    connection, arm, modes, joint, ee, _ = started_connection
    # Each reference is sent once and lives 100 ms: keep it live however late the tracker runs.
    clock = _controlled_ingress_clock(mocker, connection)
    names = [f"arm/{name}" for name in connection.robot.joint_names]
    state = JointState(ts=clock.wall, name=names, position=[0.02] * 7)
    joint.publish(state)
    wait_until(lambda: arm.submit_policy.call_count >= 1, timeout=1, interval=0.005)
    assert modes[0] == 2
    arm.command_jaw.assert_called_once_with(0.02)
    ee.publish(_pose(ts=clock.wall))
    wait_until(
        lambda: bool(modes) and modes[-1] == 0 and arm.submit_policy.call_args.args[0][0] > 0.015,
        timeout=1,
    )
    assert len(arm.submit_policy.call_args.args[0]) == 6
    assert arm.command_jaw.call_count == 1


def test_failed_start_raises_the_calibration_error_when_disable_also_fails(mocker):
    mocker.patch("dimos.control.policy_tracker.load_actor")
    connection = OpenYamConnection(can_port="fake", calibration="off")
    arm = mocker.Mock(spec=OpenYamPolicyArm)
    arm.read.return_value = ArmReading([0.0] * 7, [0.0] * 7, [0.0] * 7)
    arm.enable.side_effect = RuntimeError("calibration failed")
    arm.disable.side_effect = RuntimeError("disable failed")
    mocker.patch.object(connection, "_make_arm", return_value=arm)
    try:
        with pytest.raises(RuntimeError, match="calibration failed"):
            connection.start()
        assert "startup cleanup failed: RuntimeError: disable failed" in (
            connection.status().last_error
        )
        assert connection._tracker is None
        arm.disable.assert_called_once()
    finally:
        arm.disable.side_effect = None
        connection.stop()
    assert arm.disable.call_count == 2


@pytest.fixture
def quest_control(
    started_connection: tuple[Any, ...], mocker: MockerFixture
) -> Iterator[SimpleNamespace]:
    connection, _, _, joint, ee, feedback = started_connection
    clock = _controlled_ingress_clock(mocker, connection)
    # Stream dispatch and hand-stepped ticks must agree on the input age.
    # Feedback receipts and freshness checks must also use the same clock.
    test_time = SimpleNamespace(
        time=lambda: clock.wall,
        monotonic=lambda: clock.mono,
        perf_counter=lambda: clock.mono + clock.input_offset,
    )
    for module in (connection_source, pose_target_ik, control_coordinator, tick_loop):
        mocker.patch.object(module, "time", test_time)
    mocker.patch.object(global_config, "simulation", "")
    mocker.patch.object(TickLoop, "_loop")  # Keep startup subscriptions, step ticks by hand.
    names = [f"arm/{name}" for name in OPENYAM_ARM_JOINTS]
    tasks = openyam_quest_tasks()
    # Use the same limits for the connection and the task's kinematic model.
    model = connection.config.model
    assert model is not None
    model = model.with_renamed_joints(dict(zip(OPENYAM_ARM_JOINTS, names, strict=True)))
    tasks[0].params["robot_model"] = RobotModelConfig(
        model=model, joint_names=names, base_link="base"
    )
    tasks.append(operator_hold_task(joint_names=[names[0]]))
    coordinator = DamiaoTeleopCoordinator(
        instance_name="ControlCoordinator",
        connections=[connection.config],
        tasks=tasks,
    )
    buttons, hand, jaw = LocalTransport(), LocalTransport(), LocalTransport()
    for port, transport in {
        "arm_position_command": joint,
        "arm_joint_state": feedback,
        "ee_pose_command": ee,
        "teleop_buttons": buttons,
        "right_cartesian_command": hand,
        "left_cartesian_command": LocalTransport(),
        "right_gripper_command": jaw,
        "joint_command": LocalTransport(),
    }.items():
        coordinator.set_transport(port, transport)
    sent: list[JointState] = []
    joint.subscribe(sent.append)
    poses: list[PoseStamped] = []
    ee.subscribe(poses.append)
    try:
        coordinator.start()
        assert coordinator._tick_loop is not None
        tick = coordinator._tick_loop._tick
        wait_until(
            lambda: coordinator._connections["arm"].read_joints().get_position(names[0]) == 0,
            timeout=1,
        )
        yield SimpleNamespace(
            coordinator=coordinator,
            tick=tick,
            clock=clock,
            buttons=buttons,
            hand=hand,
            jaw=jaw,
            sent=sent,
            poses=poses,
            names=names,
        )
    finally:
        coordinator.stop()


@pytest.mark.parametrize("started_connection", [0.1, 0.2], indirect=True)
@pytest.mark.parametrize("end", ["release", "input_timeout"])
def test_quest_fallback_holds_measured_posture_and_preempts_trajectory(
    started_connection, quest_control, end
):
    connection, arm, modes, *_ = started_connection
    coordinator, tick, clock = quest_control.coordinator, quest_control.tick, quest_control.clock
    buttons, hand, sent, names = (
        quest_control.buttons,
        quest_control.hand,
        quest_control.sent,
        quest_control.names,
    )
    tick()
    clock.wall += 0.01
    clock.mono += 0.01
    coordinator.execute_trajectory(
        JointTrajectory(
            joint_names=names,
            points=[
                TrajectoryPoint(positions=[0.0] * 6),
                TrajectoryPoint(positions=[-0.2] * 6, time_from_start=1.0),
            ],
        )
    )
    tick()
    clock.wall += 0.01
    clock.mono += 0.01
    tick()
    trajectory = coordinator._trajectory_task
    assert trajectory is not None and trajectory.is_active()
    before = sent[-1].position[:6]

    grip = Buttons()
    grip.right_grip = True
    buttons.publish(grip)
    clock.wall += 0.01
    clock.mono += 0.01
    hand.publish(_pose(ts=clock.wall))
    tick()
    assert trajectory.get_state() == TrajectoryState.ABORTED
    wait_until(lambda: bool(modes) and modes[-1] == 0, timeout=1)

    measured = [0.05, 0.06, 0.07, 0.08, 0.09, 0.10]
    arm.read.return_value = ArmReading([*measured, 0.0], [0.0] * 7, [0.0] * 7)
    wait_until(
        lambda: coordinator._connections["arm"].read_joints().get_position(names[0]) == measured[0],
        timeout=1,
    )
    clock.wall += 0.01
    clock.mono += 0.01
    hand.publish(_pose(ts=clock.wall))
    tick()
    assert isinstance(connection._selected, PoseGoal)
    assert sent[-1].position[:6] == pytest.approx(measured)
    assert sent[-1].position[:6] != pytest.approx(before)

    ee_stamp = connection._last_ee_stamp
    if end == "release":
        buttons.publish(Buttons())
    else:
        # Expire the teleop input without waiting for a scheduler-dependent sleep.
        clock.input_offset = 0.3
    engaged = len(modes)
    # The write window follows the last submitted goal: let the last pose be written.
    wait_until(
        lambda: connection._policy_write_until
        == connection._selected.issued_at + connection.config.deadman_timeout_s,
        timeout=1,
        interval=0.005,
    )
    # The coordinator's hold keeps arriving while the last pose expires.
    for _ in range(11):
        clock.wall += 0.01
        clock.mono += 0.01
        tick()
    submissions = arm.submit_policy.call_count
    # The actor holds the measured posture as the pose it had been tracking.
    assert isinstance(connection._selected, PoseGoal)
    assert connection._tcp_pose is not None
    assert connection._selected.target == pytest.approx(connection._tcp_pose(tuple(measured)))
    wait_until(lambda: arm.submit_policy.call_count > submissions, timeout=1, interval=0.005)
    assert set(modes[engaged:]) == {0}
    arm.hold.assert_not_called()
    assert connection._last_ee_stamp == ee_stamp
    assert connection._joint_goal.target == pytest.approx(measured)
    assert sent[-1].position[:6] == pytest.approx(measured)
    assert not trajectory.is_active()


def test_operator_hold_preempts_direct_pose_on_any_arm_joint(
    started_connection: tuple[Any, ...], quest_control: SimpleNamespace
) -> None:
    connection, *_ = started_connection
    rig = quest_control
    hold = rig.coordinator.get_task("operator_hold")
    assert isinstance(hold, OperatorHoldTask)
    grip = Buttons()
    grip.right_grip = True
    rig.buttons.publish(grip)
    rig.hand.publish(_pose(ts=rig.clock.wall))
    hold.request("manual")
    rig.tick()
    assert isinstance(connection._selected, JointGoal)
    assert not rig.poses

    hold.acknowledge()
    rig.clock.wall += 0.01
    rig.clock.mono += 0.01
    rig.tick()
    assert not rig.poses  # A losing result does not replay after the hold clears.
    rig.buttons.publish(Buttons())
    rig.buttons.publish(grip)
    rig.hand.publish(_pose(ts=rig.clock.wall))
    rig.tick()
    assert len(rig.poses) == 1


def test_direct_pose_overshoot_keeps_jaw_commands_live(
    started_connection: tuple[Any, ...], quest_control: SimpleNamespace
) -> None:
    connection, arm, *_ = started_connection
    rig = quest_control
    measured = [1.02, -1.03, 0.3, 0.0, 0.0, 0.0]
    arm.read.return_value = ArmReading([*measured, 0.0], [0.0] * 7, [0.0] * 7)
    source = rig.coordinator._connections["arm"]
    wait_until(lambda: source.read_joints().get_position(rig.names[0]) == measured[0], timeout=1)
    grip = Buttons()
    grip.right_grip = True
    rig.buttons.publish(grip)
    rig.hand.publish(_pose(ts=rig.clock.wall))
    rig.jaw.publish(Float32(data=0.25))
    rig.tick()

    assert len(rig.poses) == 1
    # Fixture arm rotates about Z at every joint, so the anchored pose must
    # reflect the actual angle sum, not the clamped scalar values.
    assert rig.poses[0].orientation.z == pytest.approx(np.sin(sum(measured) / 2))
    assert rig.coordinator.get_joint_positions()[rig.names[0]] == measured[0]
    assert rig.coordinator.get_joint_positions()[rig.names[1]] == measured[1]
    assert rig.sent[-1].position == pytest.approx([1.0, -1.0, *measured[2:], 0.5])
    assert isinstance(connection._selected, PoseGoal)
    arm.command_jaw.assert_called_once_with(0.5)

    rig.buttons.publish(Buttons())
    for _ in range(11):
        rig.clock.wall += 0.01
        rig.clock.mono += 0.01
        rig.tick()
    assert len(rig.poses) == 1
    # The hold is the clamped posture, given to the actor as its TCP pose.
    clamped = (1.0, -1.0, *measured[2:])
    assert connection._hold is not None
    assert connection._hold[0] == pytest.approx(clamped)
    assert isinstance(connection._selected, PoseGoal)
    assert connection._tcp_pose is not None
    assert connection._selected.target == pytest.approx(connection._tcp_pose(clamped))


@pytest.mark.parametrize("started_connection", [0.1, 0.2], indirect=True)
def test_release_with_a_still_hand_changes_nothing_for_the_actor(
    started_connection: tuple[Any, ...], quest_control: SimpleNamespace
) -> None:
    connection, arm, modes, *_ = started_connection
    rig = quest_control
    grip = Buttons()
    grip.right_grip = True
    rig.buttons.publish(grip)
    rig.hand.publish(_pose(ts=rig.clock.wall))
    rig.tick()
    engaged = connection._selected
    assert isinstance(engaged, PoseGoal)
    wait_until(
        lambda: connection._policy_write_until
        == engaged.issued_at + connection.config.deadman_timeout_s,
        timeout=1,
        interval=0.005,
    )
    first = len(modes)

    rig.buttons.publish(Buttons())
    for _ in range(11):
        rig.clock.wall += 0.01
        rig.clock.mono += 0.01
        rig.tick()
    submissions = arm.submit_policy.call_count
    wait_until(lambda: arm.submit_policy.call_count > submissions, timeout=1, interval=0.005)
    # The arm stands where the hand left it: same target, same mode, same history, no halt.
    held = connection._selected
    assert isinstance(held, PoseGoal)
    assert connection._ee_goal is None
    assert held.target == engaged.target
    assert held.history_session == engaged.history_session
    assert held.issued_at == connection._joint_goal.issued_at
    assert set(modes[first:]) == {0}
    arm.hold.assert_not_called()


def test_typed_joint_ingress_uses_source_deadline_and_strict_stamp(started_connection, mocker):
    connection, arm, _, joint, _, _ = started_connection
    clock = _controlled_ingress_clock(mocker, connection)
    clock.wall = 100.0
    names = [f"arm/{name}" for name in connection.robot.joint_names]

    def publish(stamp, target):
        joint.publish(JointState(ts=stamp, name=names, position=[target] * 7))

    stamp = clock.wall - 0.09
    publish(stamp, 0.02)
    goal = connection._joint_goal
    assert goal is not None
    assert goal.target == (0.02,) * 6
    assert goal.issued_at == pytest.approx(clock.mono - 0.09, abs=1e-8, rel=0)
    assert goal.deadline == pytest.approx(clock.mono + 0.01, abs=1e-8, rel=0)
    wait_until(lambda: arm.submit_policy.call_count > 0, timeout=1, interval=0.005)
    assert connection._policy_write_until == goal.issued_at + connection.config.deadman_timeout_s
    seq = connection._command_seq
    for rejected in (stamp, stamp - 0.005, clock.wall + 0.01, clock.wall - 0.11):
        publish(rejected, 0.03)
    assert connection._joint_goal is goal
    assert connection._command_seq == seq
    arm.command_jaw.assert_called_once_with(0.02)

    # At the exact source deadline, an already computed non-idle actor
    # result must not cross the write boundary.
    selected, sample = connection._selected, connection._sample
    assert selected is not None and sample is not None
    clock.mono = goal.deadline
    assert not connection._submit_policy(selected, sample, (0.0,) * 6)

    # A halt must not reopen the replay window in the same connection session.
    with connection._hardware_lock:
        connection.halt()
    publish(stamp, 0.03)
    assert connection._joint_goal is None
    assert connection._command_seq == seq
    publish(clock.wall, 0.04)
    assert connection._joint_goal is not None
    assert connection._joint_goal.target == (0.04,) * 6
    assert connection._command_seq == seq + 1
