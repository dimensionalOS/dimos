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

"""Guarded trajectories: stop rules checked on the measured joints, one robot step a tick."""

from collections.abc import Callable

import pytest

from dimos.control.task import CoordinatorState, JointStateSnapshot
from dimos.control.tasks.trajectory_task.trajectory_task import (
    GuardStop,
    JointTrajectoryTask,
    JointTrajectoryTaskConfig,
    StopReason,
    TrajectoryExecutionStatus,
    TrajectoryGuards,
)
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.msgs.trajectory_msgs.TrajectoryStatus import TrajectoryState, TrajectoryStatus

STEP = 0.04
JOINTS = ["a", "b"]


def _ramp(goal: float, duration: float = 0.4) -> JointTrajectory:
    return JointTrajectory(
        joint_names=JOINTS,
        points=[
            TrajectoryPoint(positions=[0.0, 0.0], velocities=[0.0, 0.0]),
            TrajectoryPoint(time_from_start=duration, positions=[goal, 0.0], velocities=[0.0, 0.0]),
        ],
    )


def _run(
    task: JointTrajectoryTask,
    robot: Callable[[float, float], float],
    *,
    extra: Callable[[int], dict[str, float]] | None = None,
    max_ticks: int = 100,
) -> tuple[TrajectoryStatus, int, float]:
    """Drive the task in lockstep with a one-joint robot: ``robot(command, now) -> reading``.

    Returns the final status, the commands sent and joint ``a``'s last reading.
    """
    position = 0.0
    sent = 0
    for tick in range(max_ticks):
        readings = {"a": position, "b": 0.0, **(extra(tick) if extra else {})}
        state = CoordinatorState(
            joints=JointStateSnapshot(joint_positions=readings),
            t_now=1.0 + tick * STEP,
            dt=STEP,
        )
        output = task.compute(state)
        if output is None:
            break
        sent += 1
        assert output.positions is not None
        position = robot(dict(zip(output.joint_names, output.positions, strict=True))["a"], 0.0)
    return task.get_status(0.0), sent, position


def _task() -> JointTrajectoryTask:
    return JointTrajectoryTask(
        JointTrajectoryTaskConfig(
            joint_names=tuple(JOINTS), velocity_limits={"a": 10.0, "b": 10.0}, sample_ahead=True
        )
    )


def _start(
    task: JointTrajectoryTask, trajectory: JointTrajectory, guards: TrajectoryGuards
) -> None:
    result = task.execute(trajectory, {"a": 0.0, "b": 0.0}, guards=guards)
    assert result.status is TrajectoryExecutionStatus.ACCEPTED, result.message


def test_unguarded_sampled_ahead_takes_one_command_per_step_of_its_duration() -> None:
    task = _task()
    assert task.execute(_ramp(1.0), {"a": 0.0, "b": 0.0}).status.name == "ACCEPTED"
    status, sent, position = _run(task, lambda command, _now: command)
    assert status.state is TrajectoryState.COMPLETED
    assert sent == 10  # 0.4 s at 25 Hz, the first command already one step in
    assert position == pytest.approx(1.0)
    assert task.get_guard_stop() is None


def test_reached_once_the_joints_read_the_last_point() -> None:
    task = _task()
    _start(task, _ramp(1.0), TrajectoryGuards(reach_tolerance=0.01, stall_ticks=4))
    # A robot that lags: it covers 80% of the way to each command.
    lagging = {"position": 0.0}

    def robot(command: float, _now: float) -> float:
        lagging["position"] += 0.8 * (command - lagging["position"])
        return lagging["position"]

    status, sent, position = _run(task, robot)
    assert status.state is TrajectoryState.COMPLETED
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.REACHED and stop.succeeded
    assert 10 < sent <= 18  # the trajectory, then a few steps settling onto its end
    assert stop.end_positions["a"] == pytest.approx(position)
    assert abs(position - 1.0) <= 0.01


def test_blocked_joint_stalls_and_aborts_with_where_it_stopped() -> None:
    task = _task()
    _start(task, _ramp(1.0), TrajectoryGuards(reach_tolerance=0.01, stall_ticks=4))
    status, sent, position = _run(task, lambda command, _now: min(command, 0.3))
    assert status.state is TrajectoryState.ABORTED
    assert status.error == "stalled"
    assert task.get_guard_stop() == GuardStop(
        StopReason.STALLED, succeeded=False, end_positions={"a": pytest.approx(0.3), "b": 0.0}
    )
    assert sent < 10  # stopped before the trajectory's end
    assert not task.is_active()


def test_expected_contact_completes_and_push_keeps_pressing() -> None:
    task = _task()
    guards = TrajectoryGuards(
        reach_tolerance=0.01, stall_ticks=4, expect_contact=True, push_ticks=3
    )
    _start(task, _ramp(1.0), guards)
    pressed: list[float] = []

    def robot(command: float, _now: float) -> float:
        pressed.append(command)
        return min(command, 0.3)

    status, _sent, _position = _run(task, robot)
    assert status.state is TrajectoryState.COMPLETED
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.CONTACT and stop.succeeded
    # After the stall, three more commands press on toward the trajectory's last point.
    assert pressed[-1] > pressed[-4]


def test_tracking_error_is_contact() -> None:
    task = _task()
    _start(task, _ramp(1.0), TrajectoryGuards(contact_tolerance=0.05, contact_ticks=2))
    status, _sent, _position = _run(task, lambda command, _now: min(command, 0.2))
    assert status.state is TrajectoryState.ABORTED
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.CONTACT and not stop.succeeded


def test_settling_too_long_is_short() -> None:
    task = _task()
    guards = TrajectoryGuards(reach_tolerance=0.001, settle_ticks=3)
    _start(task, _ramp(1.0), guards)
    status, sent, _position = _run(task, lambda command, _now: 0.98 * command)
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.SHORT
    assert status.state is TrajectoryState.ABORTED
    assert sent == 10 + 3


def test_a_watched_joint_leaving_its_band_stops_the_motion() -> None:
    task = _task()
    guards = TrajectoryGuards(watch={"gripper": (0.01, 1.0)}, watch_ticks=2)
    _start(task, _ramp(1.0), guards)
    status, sent, _position = _run(
        task,
        lambda command, _now: command,
        extra=lambda tick: {"gripper": 0.5 if tick < 4 else 0.0},
    )
    assert status.state is TrajectoryState.ABORTED
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.WATCH
    assert stop.end_positions["gripper"] == 0.0
    assert stop.tripped == ("gripper",)
    assert sent == 5


def test_completed_without_a_reach_check_reports_the_reading_after_the_last_command() -> None:
    task = _task()
    _start(task, _ramp(1.0), TrajectoryGuards(stall_ticks=4))
    status, sent, _position = _run(task, lambda command, _now: command)
    assert status.state is TrajectoryState.COMPLETED
    stop = task.get_guard_stop()
    assert stop is not None and stop.reason is StopReason.COMPLETED
    assert stop.end_positions["a"] == pytest.approx(1.0)
    assert sent == 10


def test_bad_guards_are_refused() -> None:
    task = _task()
    result = task.execute(
        _ramp(1.0), {"a": 0.0, "b": 0.0}, guards=TrajectoryGuards(weights={"z": 1.0})
    )
    assert result.status is TrajectoryExecutionStatus.INVALID_TRAJECTORY
    with pytest.raises(ValueError, match="greater than or equal to 1"):
        TrajectoryGuards(contact_ticks=0)
    with pytest.raises(ValueError, match="watch band"):
        TrajectoryGuards(watch={"gripper": (1.0, 0.0)})
