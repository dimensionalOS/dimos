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

from concurrent.futures import Future
from pathlib import Path

import numpy as np
import pinocchio as pin
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS
from dimos.robot.unitree.g1 import motion_stream
from dimos.robot.unitree.g1.control_safety import G1ControlError
from dimos.robot.unitree.g1.motion_stream import LearnedMotionStream


@pytest.fixture
def stream(mocker):
    mocker.patch.object(motion_stream, "SonicMotionPlanner")
    executor = mocker.patch.object(motion_stream, "ThreadPoolExecutor").return_value
    jobs = []

    def submit(*args, **kwargs):
        future = Future()
        jobs.append((future, args, kwargs))
        return future

    executor.submit.side_effect = submit
    stream = LearnedMotionStream(Path("planner.onnx"), cpu_simulation=True)
    stream.reset(DEFAULT_QPOS)
    try:
        yield stream, jobs
    finally:
        stream.close()


def prediction():
    poses = np.tile(DEFAULT_QPOS, (80, 1))
    poses[:, 0] = np.arange(80) * 0.02
    return poses


def test_pending_planning_does_not_block_control_or_start_another_worker(stream):
    reference, jobs = stream
    first = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    second = reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.02)
    assert len(jobs) == 1
    assert not jobs[0][0].done()
    np.testing.assert_array_equal(first, second)


def test_stop_rejects_pending_moving_prediction_and_requests_idle(stream):
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=1, now=10.0)
    jobs[0][0].set_result(prediction() + np.r_[10, 0, 0, np.zeros(33)])
    result = reference.step(np.zeros(3), horizon=1, now=10.02)
    assert len(jobs) == 2
    assert jobs[1][2]["mode"] == 0
    np.testing.assert_allclose(result[:, :7], np.tile(DEFAULT_QPOS[:7], (3, 1)), atol=1e-7)


def test_recalibration_cannot_accept_previous_episode_result(stream):
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=1, now=10.0)
    initial = DEFAULT_QPOS.copy()
    initial[0] = 3
    reference.reset(initial)
    jobs[0][0].set_result(prediction())
    result = reference.step(np.zeros(3), horizon=1, now=10.02)
    np.testing.assert_array_equal(result[:, 0], [3, 3, 3])
    assert len(jobs) == 2


def test_reset_does_not_hide_timeout_of_an_existing_worker(stream):
    reference, _ = stream
    reference.step(np.ones(3) * 0.1, horizon=1, now=10.0)
    reference.reset(DEFAULT_QPOS)
    with pytest.raises(G1ControlError, match="planner inference timeout"):
        reference.step(np.zeros(3), horizon=1, now=11.01)


def test_late_result_advances_by_generation_frame_not_arrival_frame(stream):
    reference, jobs = stream
    for frame in range(4):
        reference.step(np.array([0.2, 0, 0]), horizon=12, now=10 + frame * 0.02)
    jobs[0][0].set_result(prediction())
    result = reference.step(np.array([0.2, 0, 0]), horizon=12, now=10.08)
    # Request began at frame2, arrival frame4. At blend completion (offset8),
    # use prediction frame10; restarting prediction at arrival would use frame8.
    assert result[8, 0] == pytest.approx(0.2)
    assert result[0, 0] == 0


def test_moving_reference_cannot_silently_repeat_an_exhausted_pose(stream):
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    jobs[0][0].set_result(prediction()[:4])
    with pytest.raises(G1ControlError, match="horizon exhausted"):
        reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.02)


def test_straight_drive_refreshes_reference_at_the_dense_cohort_cadence(stream):
    reference, jobs = stream
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.0)
    jobs[0][0].set_result(prediction())
    for frame in range(1, 20):
        reference.step(np.array([0.2, 0, 0]), horizon=8, now=10 + frame * 0.02)
    assert len(jobs) == 1
    reference.step(np.array([0.2, 0, 0]), horizon=8, now=10.4)
    assert len(jobs) == 2
    assert jobs[1][2]["mode"] == 1


def test_lookahead_does_not_advance_current_wrist_history_and_stop_keeps_goals(stream):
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
    np.testing.assert_array_equal(reference.wrist_targets[0], positions)
