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

from dataclasses import FrozenInstanceError, replace
from typing import Any

import numpy as np
from pydantic import ValidationError
import pytest

from dimos.control.policy_tracker import (
    ArmSample,
    JointGoal,
    PolicyTracker,
    PolicyTrackerConfig,
    PoseGoal,
    PositionGoal,
)

_TCP = (0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0)


def _config():
    return PolicyTrackerConfig(
        dof=2,
        history_len=3,
        period=0.01,
        joint_bounds=((-1.0, 1.0),) * 2,
        fk=lambda q: (q[0], q[1], *_TCP[2:]),
        model_uri="unused",
        measured_limit_tolerance=0.02,
        q_des_limit_tolerance=0.05,
    )


def test_config_rejects_invalid_field_types_and_bounds():
    config = _config()
    with pytest.raises(ValidationError, match="callable"):
        replace(config, fk=None)
    with pytest.raises(ValidationError, match="finite ordered bounds"):
        replace(config, joint_bounds=((1.0, -1.0), (-1.0, 1.0)))


@pytest.mark.parametrize("goal_type", [JointGoal, PoseGoal, PositionGoal])
def test_goal_replacement_preserves_type_and_validates_fields(goal_type):
    goal = goal_type("old", 0.0, 1.0, _TCP)
    renewed = replace(goal, session="new", deadline=2.0)
    assert type(renewed) is goal_type
    assert (renewed.session, renewed.deadline, renewed.target) == ("new", 2.0, _TCP)
    assert (goal.session, goal.deadline) == ("old", 1.0)
    with pytest.raises(FrozenInstanceError):
        goal.session = "new"
    with pytest.raises(ValidationError, match="target"):
        goal_type(session="old", issued_at=0.0, deadline=1.0, target=("not a number",))


def test_arm_sample_validates_feedback_types():
    invalid_velocity: Any = ("not a number",)
    with pytest.raises(ValidationError, match="dq"):
        ArmSample(at=0.0, q=(0.0,), dq=invalid_velocity)


def test_non_six_axis_history_advances_only_on_accepted_submissions():
    samples = iter(ArmSample(0.0, (x, -x), (0.05, 0.07)) for x in (0.1, 0.2, 0.3, 0.4))
    submissions = iter((True, False, True, True))
    observations = []

    def actor(obs):
        observations.append(obs[0].copy())
        return np.array([[len(observations) / 10, 0.5]], dtype=np.float32)

    cfg = _config()
    tracker = PolicyTracker(
        cfg,
        lambda _: next(samples),
        lambda *_: next(submissions),
        lambda goal: pytest.fail(f"Unexpected policy failure for {goal}"),
        actor=actor,
    )
    try:
        tracker._step(JointGoal("a", 0, 1, (0.7, 0.8)))
        tracker._step(PoseGoal("a", 0, 1, _TCP))
        tracker._step(PositionGoal("a", 0, 1, _TCP))
        tracker._step(PoseGoal("b", 0, 1, _TCP))
    finally:
        tracker.close()
    history, goals = np.split(np.stack(observations), [cfg.history_len * cfg.history_width], axis=1)
    history = history.reshape(4, 3, 7)
    np.testing.assert_allclose(
        history[:, -1, 4:6], [[0.1, -0.1], [0.1, 0.5], [0.1, 0.5], [0.4, -0.4]]
    )
    np.testing.assert_allclose(history[2, :, 0], [0.1, 0.1, 0.3])
    np.testing.assert_array_equal(history[:, :, -1], [[0, 0, 1], [0, 1, 1], [0, 1, 1], [0, 0, 1]])
    np.testing.assert_allclose(goals[:, :7], [(0.7, 0.8, *_TCP[2:]), _TCP, _TCP, _TCP])
    np.testing.assert_allclose(goals[:, 7:], [[0.7, 0.8, 2], [0, 0, 0], [0, 0, 1], [0, 0, 0]])


@pytest.mark.parametrize(
    "measured, goal, output, error",
    [
        (1.03, 0.2, 0.3, "invalid policy feedback"),
        (0.1, 1.01, 0.3, "out-of-range planned reference"),
        (1.01, 0.2, 1.06, "out-of-range q_des"),
        (-1.01, 0.2, -1.06, "out-of-range q_des"),
        (0.1, 0.2, float("nan"), "non-finite"),
        (0.1, 0.2, float("inf"), "non-finite"),
    ],
)
def test_bad_sample_reference_or_action_never_submits(measured, goal, output, error):
    def forbidden(*_):
        pytest.fail("invalid command should never submit")

    tracker = PolicyTracker(
        _config(),
        lambda _: ArmSample(0.0, (measured, 0.0), (0.0, 0.0)),
        forbidden,
        forbidden,
        actor=lambda _: np.array([[output, 0.0]], dtype=np.float32),
    )
    try:
        with pytest.raises(ValueError, match=error):
            tracker._step(JointGoal("session", 0, 1, (goal, 0.0)))
    finally:
        tracker.close()


def test_policy_passes_through_q_des_within_tolerance_and_records_it_in_history():
    observations = []
    submitted = []
    measured = (1.01, -1.01)

    def actor(obs):
        observations.append(obs.copy())
        return np.array(
            [[1.04, -1.04] if len(observations) == 1 else [0.8, -0.8]], dtype=np.float32
        )

    def submit(goal, sample, q_des):
        submitted.append(q_des)
        return True

    tracker = PolicyTracker(
        _config(),
        lambda _: ArmSample(0.0, measured, (0.0, 0.0)),
        submit,
        lambda _: pytest.fail("unexpected policy failure"),
        actor=actor,
    )
    try:
        goal = JointGoal("recovery", 0, 1, (0.8, -0.8))
        tracker._step(goal)
        tracker._step(goal)
    finally:
        tracker.close()
    assert submitted[0] == tuple(np.array([1.04, -1.04], dtype=np.float32).tolist())
    assert submitted[1] == pytest.approx((0.8, -0.8))
    assert observations[1][0, 14:16] == pytest.approx(measured)
    np.testing.assert_array_equal(observations[1][0, 18:20], submitted[0])
