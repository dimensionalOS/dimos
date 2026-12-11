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

"""Approach geometry and grading from real mem2 artifacts, not claimed success."""

from dataclasses import asdict
import importlib.util
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.control.holosoma.policy import KeypointPoses
from dimos.evals.agents.g1_reach import ReachSubject
from dimos.evals.environments.base import Environment
from dimos.evals.environments.g1_reach import (
    DURATIONS,
    STAGES,
    ReachEnvironment,
    approach_targets,
    grade_reach,
)
from dimos.evals.environments.lib.arrival import ArrivalSample
from dimos.evals.types import Outcome
from dimos.memory.store.sqlite import SqliteStore


def test_approach_is_object_relative_and_torso_is_prescribed_robot_pose():
    rotation = Rotation.from_euler("zyx", [0.8, 0.1, -0.07])
    tote = KeypointPoses(np.array([[1.2, -0.4, 0.72]]), rotation.as_quat(scalar_first=True)[None])
    robot = KeypointPoses(np.arange(18, dtype=float).reshape(6, 3), np.tile([1.0, 0, 0, 0], (6, 1)))
    above, outside = approach_targets(tote, robot)
    np.testing.assert_allclose(
        rotation.inv().apply(above.positions[:2] - tote.positions[0]),
        [[0.390, -0.06, 0.30], [0.390, 0.06, 0.30]],
    )
    np.testing.assert_allclose(
        rotation.inv().apply(outside.positions[:2] - tote.positions[0]),
        [[0.390, -0.06, 0.191], [0.390, 0.06, 0.191]],
    )
    np.testing.assert_array_equal(above.positions[2], robot.positions[1])
    np.testing.assert_array_equal(above.orientations[2], robot.orientations[1])
    tool_rotation = rotation.inv() * Rotation.from_quat(above.orientations[:2], scalar_first=True)
    np.testing.assert_allclose(tool_rotation.apply([1, 0, 0]), [[-1, 0, 0], [-1, 0, 0]], atol=1e-14)
    np.testing.assert_allclose(tool_rotation.apply([0, 1, 0]), [[0, 0, -1], [0, 0, 1]], atol=1e-14)
    above.positions[:] = 0
    assert outside.positions[2, 0] == 3.0
    assert robot.positions[1, 0] == 3.0


@pytest.fixture
def arrival_rows():
    rows = []
    start = 1.0
    for stage, duration in zip(STAGES, DURATIONS, strict=True):
        for frame in range(round((duration + 0.2) * 50) + 1):
            sample = ArrivalSample(
                time=start + frame / 50,
                position_errors=(0.005, 0.006),
                orientation_errors=(0.01, 0.02),
                linear_speeds=(0.001, 0.001),
                angular_speeds=(0.002, 0.002),
            )
            rows.append(
                {
                    "stage": stage,
                    "failure": None,
                    "arm_contact_force_n": 0.0,
                    "arrival_sample": asdict(sample),
                }
            )
        start = sample.time + 0.02
    return rows


@pytest.fixture
def score(tmp_path, mocker):
    def run(rows, failure=None):
        db = tmp_path / "recording.db"
        with SqliteStore(path=db) as store:
            stream = store.stream("reach", dict, codec="pickle")
            for index, row in enumerate(rows):
                stream.append(row, ts=index / 50)
        metrics = tmp_path / "metrics.json"
        metrics.write_text(json.dumps({"failure": failure, "completed_stages": list(STAGES)}))
        return grade_reach(
            Outcome(trajectory=mocker.Mock(), artifacts={"recording": db, "metrics": metrics})
        )

    return run


def test_both_physical_arrivals_pass(score, arrival_rows):
    assert score(arrival_rows) == 1.0


@pytest.mark.parametrize("force", [1.01, float("nan"), float("inf"), -1.0])
def test_contact_or_invalid_force_rejects_claimed_success(score, arrival_rows, force):
    arrival_rows[-1]["arm_contact_force_n"] = force
    assert score(arrival_rows) == 0.0


def test_time_complete_but_endpoint_missed_does_not_pass(score, arrival_rows):
    for row in arrival_rows:
        row["arrival_sample"]["position_errors"] = (0.05, 0.04)
    assert score(arrival_rows) == 0.0


def test_incomplete_second_dwell_does_not_pass(score, arrival_rows):
    assert score(arrival_rows[:-1]) == 0.0


def test_skipped_first_stage_does_not_pass(score, arrival_rows):
    assert score([row for row in arrival_rows if row["stage"] == STAGES[1]]) == 0.0


def test_reset_clock_does_not_pass(score, arrival_rows):
    arrival_rows[-1]["arrival_sample"]["time"] = 0.0
    assert score(arrival_rows) == 0.0


@pytest.mark.parametrize("offset", [-10.0, 1.0])
def test_clock_reset_or_gap_between_stages_does_not_pass(score, arrival_rows, offset):
    for row in arrival_rows:
        if row["stage"] == STAGES[1]:
            row["arrival_sample"]["time"] += offset
    assert score(arrival_rows) == 0.0


def test_failed_episode_cannot_be_overridden_by_good_endpoints(score, arrival_rows):
    assert score(arrival_rows, failure="joint velocity cutoff") == 0.0


def test_empty_recording_does_not_pass(score):
    assert score([]) == 0.0


@pytest.mark.parametrize("variant", ["local", "sonic", "humanoid_gpt"])
def test_incompatible_policy_contract_rejected_before_physics(variant):
    with pytest.raises(ValueError):
        ReachSubject(variant=variant)


def test_live_modules_rejected_before_physics(mocker):
    subject = ReachSubject(modules=("unitree-g1-sonic-wbc",))
    with pytest.raises(ValueError, match="without modules"):
        subject.preflight(ReachEnvironment())
    with pytest.raises(ValueError, match="without modules"):
        ReachSubject().preflight(mocker.Mock(spec=Environment))
