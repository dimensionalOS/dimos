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
    PROTOCOLS,
    REFINEMENT,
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
    def run(rows, failure=None, manifest=None):
        db = tmp_path / "recording.db"
        with SqliteStore(path=db) as store:
            stream = store.stream("reach", dict, codec="pickle")
            for index, row in enumerate(rows):
                stream.append(row, ts=index / 50)
        metrics = tmp_path / "metrics.json"
        scenario = (
            manifest.get("config", {}).get("scenario", "near_handle") if manifest else "near_handle"
        )
        metrics.write_text(
            json.dumps(
                {
                    "failure": failure,
                    "completed_stages": list(PROTOCOLS[scenario].stages),
                    "scenario": scenario,
                    "refinement": manifest["refinement"] if manifest else "none",
                }
            )
        )
        artifacts = {"recording": db, "metrics": metrics}
        if manifest is not None:
            manifest_path = tmp_path / "manifest.json"
            manifest_path.write_text(json.dumps(manifest))
            artifacts["manifest"] = manifest_path
        return grade_reach(Outcome(trajectory=mocker.Mock(), artifacts=artifacts))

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


@pytest.fixture
def refined_case():
    goal = np.array([[0.3, -0.06, 1.0], [0.3, 0.06, 1.0], [0, 0, 0.8]])
    rows = []
    start = 1.0
    for index, stage in enumerate(STAGES):
        reference_started = start
        duration = DURATIONS[index]
        frames = 376 if index == 0 else 111
        for frame in range(frames):
            now = start + frame / 50
            error = 0.03 if index == 0 and frame <= 315 else 0.005
            positions = np.zeros((6, 3))
            positions[[4, 5]] = goal[:2] + np.array([0, 0, error])
            sample = ArrivalSample(now, (error, error), (0, 0), (0.001, 0.001), (0.001, 0.001))
            correction = None
            if index == 0 and frame == 315:
                corrected = goal.copy()
                corrected[:2, 2] -= 0.021
                correction = {"positions": corrected.tolist()}
            rows.append(
                {
                    "stage": stage,
                    "failure": None,
                    "arm_contact_force_n": 0.0,
                    "arrival_sample": asdict(sample),
                    "world_keypoints": positions.tolist(),
                    "reference_started_at": reference_started,
                    "reference_duration": duration,
                    "correction": correction,
                }
            )
            if correction is not None:
                reference_started, duration = now, REFINEMENT.duration
        start = now + 0.02
    manifest = {
        "refinement": "bounded_position",
        "refinement_limits": asdict(REFINEMENT),
        "targets": [{"positions": goal.tolist()} for _ in STAGES],
    }
    return rows, manifest


def test_refined_arrival_uses_fixed_goal_and_waits_for_revised_reference(score, refined_case):
    rows, manifest = refined_case
    assert score(rows, manifest=manifest) == 1.0


def test_refinement_cannot_relabel_biased_reference_as_physical_goal(score, refined_case):
    rows, manifest = refined_case
    rows[-1]["world_keypoints"][4][2] += 0.03
    assert score(rows, manifest=manifest) == 0.0


def test_refinement_cannot_restart_the_arrival_deadline(score, refined_case):
    rows, manifest = refined_case
    rows[-1]["reference_started_at"] += 0.02
    assert score(rows, manifest=manifest) == 0.0


def test_unbounded_reference_correction_cannot_pass(score, refined_case):
    rows, manifest = refined_case
    rows[315]["correction"]["positions"][0][2] -= 0.1
    assert score(rows, manifest=manifest) == 0.0


def test_correction_while_moving_cannot_pass(score, refined_case):
    rows, manifest = refined_case
    rows[315]["arrival_sample"]["linear_speeds"] = (0.031, 0.001)
    assert score(rows, manifest=manifest) == 0.0


def test_position_refinement_cannot_ignore_wrist_orientation_failure(score, refined_case):
    rows, manifest = refined_case
    rows[315]["arrival_sample"]["orientation_errors"] = (0.25, 0.01)
    assert score(rows, manifest=manifest) == 0.0


def test_overhead_grasp_raises_hands_before_moving_the_prescribed_torso():
    object_rotation = Rotation.from_euler("zyx", [0.8, 0.1, -0.07])
    tote = KeypointPoses(
        np.array([[1.2, -0.4, 0.72]]), object_rotation.as_quat(scalar_first=True)[None]
    )
    robot = KeypointPoses(np.arange(18, dtype=float).reshape(6, 3), np.tile([1.0, 0, 0, 0], (6, 1)))

    raised, above, lowered = approach_targets(tote, robot, "opposed_overhead")

    np.testing.assert_array_equal(raised.positions[2], robot.positions[1])
    np.testing.assert_array_equal(raised.orientations[2], robot.orientations[1])
    np.testing.assert_allclose(
        above.positions[2] - robot.positions[1], object_rotation.apply([0, 0.18, 0])
    )
    np.testing.assert_allclose(
        Rotation.from_quat(above.orientations[2], scalar_first=True).as_rotvec(), [0, 0.30, 0]
    )
    for target, forward, height in ((raised, -0.40, 0.41), (above, 0, 0.41), (lowered, 0, 0.331)):
        np.testing.assert_allclose(
            object_rotation.inv().apply(target.positions[:2] - tote.positions[0]),
            [[-0.194, forward, height], [0.194, forward, height]],
            atol=1e-14,
        )
        tool = object_rotation.inv() * Rotation.from_quat(
            target.orientations[:2], scalar_first=True
        )
        np.testing.assert_allclose(tool.apply([1, 0, 0]), [[0, 0, -1]] * 2, atol=1e-14)
        np.testing.assert_allclose(tool.apply([0, 1, 0]), [[1, 0, 0]] * 2, atol=1e-14)
    np.testing.assert_array_equal(lowered.positions[2], above.positions[2])


@pytest.fixture
def overhead_case():
    protocol = PROTOCOLS["opposed_overhead"]
    positions = np.array([[0.3, -0.194, 1.0], [0.3, 0.194, 1.0], [0, 0, 0.8]])
    orientations = np.tile([1.0, 0, 0, 0], (3, 1))
    rows = []
    start = 1.0
    for stage, duration in zip(protocol.stages, protocol.durations, strict=True):
        for frame in range(round((duration + 0.2) * 50) + 1):
            now = start + frame / 50
            actual = np.zeros((6, 3))
            actual[[4, 5, 1]] = positions + np.array([0, 0, 0.005])
            rows.append(
                {
                    "stage": stage,
                    "failure": None,
                    "arm_contact_force_n": 0.0,
                    "world_keypoints": actual.tolist(),
                    "world_orientations": np.tile([1.0, 0, 0, 0], (6, 1)).tolist(),
                    "arrival_sample": asdict(
                        ArrivalSample(now, (0.005,) * 3, (0.0,) * 3, (0.001,) * 3, (0.001,) * 3)
                    ),
                }
            )
        start = now + 0.02
    manifest = {
        "config": {"scenario": "opposed_overhead"},
        "refinement": "none",
        "targets": [
            {"positions": positions.tolist(), "orientations": orientations.tolist()}
            for _ in protocol.stages
        ],
    }
    return rows, manifest


def test_overhead_grading_requires_all_three_physical_arrivals(score, overhead_case):
    rows, manifest = overhead_case
    assert score(rows, manifest=manifest) == 1.0


@pytest.mark.parametrize("part", ["position", "orientation", "unobserved", "skipped_stage"])
def test_overhead_grading_rejects_unreached_torso_or_skipped_approach(score, overhead_case, part):
    rows, manifest = overhead_case
    if part == "position":
        rows[-1]["world_keypoints"][1][0] += 0.04
    elif part == "orientation":
        rows[-1]["world_orientations"][1] = (
            Rotation.from_euler("y", 0.2).as_quat(scalar_first=True).tolist()
        )
    elif part == "unobserved":
        rows[-1]["arrival_sample"]["position_errors"] = (0.005, 0.005)
    else:
        rows[:] = [row for row in rows if row["stage"] != "approach_handles"]
    assert score(rows, manifest=manifest) == 0.0
