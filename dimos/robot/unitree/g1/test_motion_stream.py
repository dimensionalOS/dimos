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

"""Planner scheduling, stop/reset epochs and reference preview continuity."""

from collections.abc import Iterator
from concurrent.futures import Future
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
import pinocchio as pin
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS
from dimos.robot.unitree.g1 import motion_stream
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.robot.unitree.g1.motion_stream import LearnedMotionStream

Plan = NDArray[np.float64]
Job = tuple[Future[Plan], tuple[Any, ...], dict[str, Any]]
StreamFixture = tuple[LearnedMotionStream, list[Job]]


@pytest.fixture
def stream(mocker: MockerFixture) -> Iterator[StreamFixture]:
    mocker.patch.object(motion_stream, "SonicMotionPlanner")
    executor = mocker.patch.object(motion_stream, "ThreadPoolExecutor").return_value
    jobs: list[Job] = []

    def submit(*args: Any, **kwargs: Any) -> Future[Plan]:
        future: Future[Plan] = Future()
        jobs.append((future, args, kwargs))
        return future

    executor.submit.side_effect = submit
    stream = LearnedMotionStream(Path("planner.onnx"), cpu_simulation=True)
    stream.reset(DEFAULT_QPOS)
    try:
        yield stream, jobs
    finally:
        stream.close()


def prediction() -> Plan:
    poses: Plan = np.tile(DEFAULT_QPOS, (80, 1))
    poses[:, 0] = np.arange(80) * 0.02
    return poses


def test_remote_planning_never_loads_a_second_model_in_control(mocker: MockerFixture) -> None:
    local = mocker.patch.object(motion_stream, "SonicMotionPlanner")
    remote = mocker.Mock()
    remote.plan_locomotion.return_value = prediction()
    stream = LearnedMotionStream(Path("unused.onnx"), cpu_simulation=False, planner=remote)
    try:
        stream.warm_up(DEFAULT_QPOS)
        stream.reset(DEFAULT_QPOS)
        stream.step(np.array([0.2, 0, 0]), horizon=9, now=10.0)
        assert stream.future is not None
        stream.future.result(timeout=1)
        stream.step(np.zeros(3), horizon=9, now=10.02)
    finally:
        stream.close()
    local.assert_not_called()
    assert remote.plan_locomotion.call_count >= 3
    assert remote.plan_locomotion.call_args_list[2].kwargs["speed"] == 0.2


def test_pending_planning_does_not_block_control_or_start_another_worker(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    first = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    second = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.02)
    assert len(jobs) == 1
    assert not jobs[0][0].done()
    np.testing.assert_array_equal(first, second)


def test_walk_entry_preserves_the_hold_and_only_converts_planner_height(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    measured = DEFAULT_QPOS.copy()
    measured[2] = -0.51
    measured[7 + 22] += 0.17
    held = DEFAULT_QPOS.astype(np.float64)
    held[:3] = [0.01, -0.025, -0.506]
    command = np.array([0.3, 0, 0])
    reference.reset(measured, held=held, floor_z=-1.25)
    for tick in range(6):
        window = reference.step(command, horizon=8, now=10 + tick * 0.02)
        np.testing.assert_array_equal(window, np.tile(held, (10, 1)))
    context = jobs[0][1][1]
    expected = np.concatenate((measured[:7], held[7:]))
    expected[2] = 0.74
    np.testing.assert_allclose(context, np.tile(expected, (4, 1)))
    generated = prediction()
    generated[:, 2] = 0.75
    jobs[0][0].set_result(generated)
    window = reference.step(command, horizon=8, now=10.12)
    np.testing.assert_allclose(window[0], held)
    np.testing.assert_allclose(window[8, :3], [generated[12, 0], 0.0, -0.5])
    assert np.all(np.diff(window[:, 2]) >= 0)
    reference.step(np.zeros(3), horizon=8, now=10.14)
    np.testing.assert_allclose(jobs[1][1][1][-1, 2], 0.75)
    reference.reset(DEFAULT_QPOS)
    assert reference.floor_z == 0 and reference.entry_pose is None


def test_steady_drive_ignores_roundoff_but_compares_stick_changes_to_last_plan(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    reference.step(np.array([-0.13, 0, 0]), horizon=8, now=10.0)
    jobs[0][0].set_result(prediction())

    for tick, speed in enumerate([-0.13000000000000003, -0.13, -0.15, -0.17] * 3, 1):
        reference.step(np.array([speed, 1e-18, 0]), horizon=8, now=10 + tick * 0.02)
    assert len(jobs) == 1

    reference.step(np.array([-0.19, 0, 0]), horizon=8, now=10.26)
    assert len(jobs) == 2
    assert jobs[-1][2]["speed"] == pytest.approx(0.19)


def test_small_changes_across_walk_and_turn_boundaries_replan_after_blending(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    for i, (speed, yaw, mode) in enumerate(
        [(0.049, 0, 0), (0.051, 0, 1), (0.051, 0.04, 1), (0.051, 0, 1), (0.049, 0, 0)]
    ):
        for tick in range(10):
            reference.step(np.array([speed, 0, yaw]), horizon=8, now=10 + (i * 10 + tick) * 0.02)
            assert len(jobs) == i + 1
            if tick == 0:
                assert jobs[-1][2]["mode"] == mode
                jobs[-1][0].set_result(prediction())


@pytest.mark.parametrize("arrival", [1, 5])
def test_reverse_to_turn_uses_fully_blended_context_even_with_stick_changes(
    stream: StreamFixture, arrival: int
) -> None:
    reference, jobs = stream
    reference.step(np.array([-0.2, 0, 0]), horizon=8, now=10.0)
    for tick in range(1, max(arrival, 2) + 9):
        if tick == arrival:
            jobs[0][0].set_result(prediction())
        yaw = 0.25 if tick >= 5 else 0
        reference.step(
            np.array([0, 0, yaw]) if yaw else np.array([-0.2, 0, 0]),
            horizon=8,
            now=10 + tick * 0.02,
        )
        if tick < max(arrival, 2) + 8:
            assert len(jobs) == 1

    assert len(jobs) == 2
    assert jobs[1][2]["mode"] == 0
    context = jobs[1][1][1]
    assert context[0, 0] == pytest.approx((max(arrival, 2) + 8) * 0.02)


def test_turn_does_not_condition_on_an_unfinished_step_and_release_bypasses_blend(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    for tick in range(16):
        reference.step(np.array([-0.2, 0, 0.25]), horizon=8, now=10 + tick * 0.02)
        if tick == 0 or tick == 15:
            jobs[-1][0].set_result(prediction())
        assert len(jobs) == 1 + (tick >= 15)

    reference.step(np.array([-0.2, 0, 0.25]), horizon=8, now=10.32)
    reference.step(np.zeros(3), horizon=8, now=10.34)
    assert len(jobs) == 3
    assert jobs[-1][2]["mode"] == 0
    assert jobs[-1][2]["speed"] == 0


@pytest.mark.parametrize("tracking", [False, True])
def test_generated_ankle_overshoot_is_bounded_before_preview_and_replanning(
    stream: StreamFixture, tracking: bool
) -> None:
    reference, jobs = stream
    if tracking:
        reference.set_wrists(np.zeros((2, 3)), np.array([[1.0, 0, 0, 0]] * 2))
    col = G1_JOINT_NAMES.index("g1/right_ankle_roll")
    poses = prediction()
    poses[:, 7 + col] = -0.26301464  # Observed on a reverse-to-left-turn transition.
    lower = reference.wrists.lower[col]
    for tick in range(16):
        window = reference.step(np.array([0, 0, 0.25]), horizon=8, now=10 + tick * 0.02)
        if tick == 0:
            jobs[0][0].set_result(poses)
        assert np.all(window[:, 7 + col] >= lower)
    assert window[0, 7 + col] == lower
    np.testing.assert_array_equal(jobs[1][1][1][:, 7 + col], lower)
    status = reference.status(10.3)
    assert status["bounded_plans"] == 1
    assert status["last_projection"] == {
        "frame": 10,
        "joint": "g1/right_ankle_roll",
        "predicted_rad": pytest.approx(-0.26301464),
        "limit_rad": lower,
    }
    reference.reset(DEFAULT_QPOS)
    assert reference.status(10.4)["last_projection"] is None
    assert reference.status(10.4)["bounded_plans"] == 0


@pytest.mark.parametrize(
    "angle, reason", [(np.nan, "invalid dense trajectory"), (10.0, "right_ankle_roll")]
)
def test_corrupt_prediction_never_replaces_the_valid_plan(
    stream: StreamFixture, angle: float, reason: str
) -> None:
    reference, jobs = stream
    reference.step(np.array([-0.2, 0, 0]), horizon=8, now=10)
    assert reference.plan is not None
    original = reference.plan.copy()
    poses = prediction()
    poses[35, 7 + G1_JOINT_NAMES.index("g1/right_ankle_roll")] = angle
    jobs[0][0].set_result(poses)

    with pytest.raises(G1ControlError, match=reason):
        reference.step(np.array([-0.2, 0, 0]), horizon=8, now=10.02)
    np.testing.assert_array_equal(reference.plan, original)


def test_stop_rejects_pending_moving_prediction_and_requests_idle(stream: StreamFixture) -> None:
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=1, now=10.0)
    jobs[0][0].set_result(prediction() + np.r_[10, 0, 0, np.zeros(33)])
    result = reference.step(np.zeros(3), horizon=1, now=10.02)
    assert len(jobs) == 2
    assert jobs[1][2]["mode"] == 0
    np.testing.assert_allclose(result[:, :7], np.tile(DEFAULT_QPOS[:7], (3, 1)), atol=1e-7)


def test_recalibration_cannot_accept_previous_episode_result(stream: StreamFixture) -> None:
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=1, now=10.0)
    initial = DEFAULT_QPOS.copy()
    initial[0] = 3
    reference.reset(initial)
    jobs[0][0].set_result(prediction())
    result = reference.step(np.zeros(3), horizon=1, now=10.02)
    np.testing.assert_array_equal(result[:, 0], [3, 3, 3])
    assert len(jobs) == 2


def test_reset_does_not_hide_timeout_of_an_existing_worker(stream: StreamFixture) -> None:
    reference, _ = stream
    reference.step(np.ones(3) * 0.1, horizon=1, now=10.0)
    reference.reset(DEFAULT_QPOS)
    with pytest.raises(G1ControlError, match="planner inference timeout"):
        reference.step(np.zeros(3), horizon=1, now=11.01)


def test_late_result_advances_by_generation_frame_not_arrival_frame(stream: StreamFixture) -> None:
    reference, jobs = stream
    for frame in range(4):
        reference.step(np.array([0.2, 0, 0]), horizon=12, now=10 + frame * 0.02)
    jobs[0][0].set_result(prediction())
    result = reference.step(np.array([0.2, 0, 0]), horizon=12, now=10.08)
    # Request began at frame2, arrival frame4. At blend completion (offset8),
    # use prediction frame10; restarting prediction at arrival would use frame8.
    assert result[8, 0] == pytest.approx(0.2)
    assert result[0, 0] == 0


def test_moving_reference_cannot_silently_repeat_an_exhausted_pose(stream: StreamFixture) -> None:
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    jobs[0][0].set_result(prediction()[:4])
    with pytest.raises(G1ControlError, match="horizon exhausted"):
        reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.02)


def test_straight_drive_refreshes_reference_at_the_dense_cohort_cadence(
    stream: StreamFixture,
) -> None:
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    jobs[0][0].set_result(prediction())
    for frame in range(1, 20):
        reference.step(np.array([0.2, 0, 0]), horizon=8, now=10 + frame * 0.02)
    assert len(jobs) == 1
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.4)
    assert len(jobs) == 2
    assert jobs[1][2]["mode"] == 1


@pytest.mark.parametrize("bad_frame", [0, 1])
def test_bad_wrist_update_keeps_gait_and_recovers_in_current_or_preview(
    stream: StreamFixture, mocker: MockerFixture, bad_frame: int
) -> None:
    reference, _ = stream
    solver = reference.wrists
    q = pin.neutral(solver.model)
    q[solver.q_indices] = DEFAULT_QPOS[7:]
    pin.framesForwardKinematics(solver.model, solver.data, q)
    poses = [solver.data.oMf[i].copy() for i in solver.frames[:2]]
    positions = np.array([p.translation for p in poses])
    orientations = Rotation.from_matrix([p.rotation for p in poses]).as_quat(scalar_first=True)
    reference.set_wrists(positions, orientations)
    assert reference.plan is not None
    reference.plan[:, 7] += np.arange(len(reference.plan)) * 0.001

    # At the exact FK target each frame needs one increment. Corrupt only
    # that increment, after the planner and the input poses passed validation.
    solve = np.linalg.solve
    count = 0

    def fail_once(a: Plan, b: Plan) -> Plan:
        nonlocal count
        if a.shape == (17, 17):
            count += 1
            if count == bad_frame + 1:
                return np.full_like(b, np.nan)
        return solve(a, b).astype(np.float64, copy=False)

    mocker.patch.object(np.linalg, "solve", fail_once)
    window = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    assert np.isfinite(window).all()
    np.testing.assert_array_equal(window[:, :19], reference.plan[: len(window), :19])
    np.testing.assert_allclose(window[:, 19:], reference.plan[: len(window), 19:], atol=1e-8)
    status = reference.status(10.0)
    assert status["rejected_wrist_solves"] == int(bad_frame == 0)
    assert status["rejected_preview_wrist_solves"] == int(bad_frame == 1)

    positions[:, 0] += 0.03
    reference.set_wrists(positions, orientations)
    next_window = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.02)
    assert np.isfinite(next_window).all()
    assert np.max(np.abs(next_window[0, 19:] - window[0, 19:])) > 0.001
    np.testing.assert_array_equal(solver.previous, next_window[0, 7:])


def test_lookahead_does_not_advance_current_wrist_history_and_stop_keeps_goals(
    stream: StreamFixture,
) -> None:
    reference, _ = stream
    solver = reference.wrists
    q = pin.neutral(solver.model)
    q[solver.q_indices] = DEFAULT_QPOS[7:]
    pin.framesForwardKinematics(solver.model, solver.data, q)
    poses = [solver.data.oMf[i].copy() for i in solver.frames[:2]]
    positions = np.array([p.translation for p in poses])
    positions[:, 0] += 0.05
    orientations = Rotation.from_matrix([p.rotation for p in poses]).as_quat(scalar_first=True)
    reference.set_wrists(positions, orientations)
    first = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    np.testing.assert_array_equal(reference.wrists.previous, first[0, 7:])
    assert np.max(np.abs(first[-1, 19:] - first[0, 19:])) > 0.01
    second = reference.step(np.zeros(3), horizon=8, now=10.02)
    assert np.max(np.abs(second[0, 19:] - first[0, 19:])) <= 0.040000001
    assert reference.wrist_targets is not None
    np.testing.assert_array_equal(reference.wrist_targets[0], positions)
