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

"""Reports preserve failed and errored trials rather than dropping them."""

from copy import deepcopy
import json

import pytest

from dimos.evals.reports.g1_tracking import read_runs, write_report


def test_infrastructure_failure_remains_a_failed_trial(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    (run / "manifest.json").write_text(
        json.dumps({"source": {"value": "dense"}, "agent": {"kwargs": {"policy": "sonic"}}})
    )
    (run / "results.jsonl").write_text(
        json.dumps({"case_id": "seed0", "passed": False, "error": "model checksum mismatch"}) + "\n"
    )

    rows = read_runs([run])
    write_report(rows, tmp_path / "report")

    assert rows[0]["passed"] is False
    assert rows[0]["metrics"] == {}
    text = (tmp_path / "report/README.md").read_text()
    assert "0/1" in text
    assert "model checksum mismatch" in text
    assert (
        json.loads((tmp_path / "report/results.json").read_text())[0]["error"]
        == "model checksum mismatch"
    )


def test_dense_and_sparse_runs_are_not_pooled_into_one_policy_score(tmp_path):
    rows = [
        {
            "suite": "matched",
            "policy": "holosoma_global_mocap",
            "reference_mode": mode,
            "case": "seed0",
            "passed": passed,
            "error": "",
            "manifest": {"config": {"root_delay_frames": 0}},
            "metrics": {
                "root_rmse_m": 0.02,
                "wrist_rmse_m": 0.03,
                "peak_joint_velocity_rad_s": 1.0,
            },
        }
        for mode, passed in [("dense", True), ("three_point", False)]
    ]

    write_report(rows, tmp_path / "report")

    text = (tmp_path / "report/README.md").read_text()
    assert "holosoma_global_mocap / dense / 0 frames | 1/1" in text
    assert "holosoma_global_mocap / three_point / 0 frames | 0/1" in text
    assert "1/2" not in text


@pytest.fixture
def comparison_row():
    return {
        "suite": "matched",
        "policy": "holosoma_global_mocap",
        "reference_mode": "dense",
        "case": "seed0",
        "passed": True,
        "error": "",
        "manifest": {
            "motion_sha256": "a" * 64,
            "plant_sha256": "b" * 64,
            "config": {"seed": 0, "heading_rad": 0.0, "gripper_opening": 0.6},
        },
        "metrics": {"root_rmse_m": 0.02, "wrist_rmse_m": 0.03, "peak_joint_velocity_rad_s": 1.0},
    }


@pytest.mark.parametrize(
    "difference",
    [
        "motion",
        "plant",
        "heading",
        "grippers",
        "handover",
        "arrival",
        "walk",
        "root_error",
        "pd_encoding",
        "joint_limits",
        "velocity_limits",
        "root_response",
    ],
)
def test_changed_reference_or_physics_conditions_cannot_share_a_score(
    tmp_path, comparison_row, difference
):
    other = deepcopy(comparison_row)
    other["passed"] = False
    replacements = {
        "motion": {"motion_sha256": "c" * 64},
        "plant": {"plant_sha256": "d" * 64},
        "heading": {"config": {"seed": 0, "heading_rad": 3.14, "gripper_opening": 0.6}},
        "grippers": {"config": {"seed": 0, "heading_rad": 0.0, "gripper_opening": 1.0}},
        "handover": {"handover": {"frame": 150, "destination": {"policy": "sonic"}}},
        "walk": {"walk_transition": {"frame": 100, "posture": "abrupt_counterfactual"}},
        "root_error": {"config": {"root_error": {"kind": "dropout", "start_frame": 100}}},
        "pd_encoding": {"pd_encoding": "bounded_position_velocity_effort_v2"},
        "joint_limits": {"joint_target_limits": "preserve_pd"},
        "velocity_limits": {"velocity_command_bounds": [[-30.0, 30.0]]},
        "root_response": {"root_loss_response": "latched_joint_hold"},
        "arrival": {
            "config": {
                "seed": 0,
                "heading_rad": 0.0,
                "gripper_opening": 0.6,
                "arrival": {"position": 0.015},
            }
        },
    }
    other["manifest"].update(replacements[difference])

    write_report([comparison_row, other], tmp_path / "report")

    text = (tmp_path / "report/README.md").read_text()
    assert "1/1" in text and "0/1" in text
    assert "1/2" not in text
    assert len(json.loads((tmp_path / "report/conditions.json").read_text())) == 2


def test_walk_report_does_not_present_post_entry_reference_errors_as_gait_fidelity(
    tmp_path, comparison_row
):
    comparison_row["passed"] = False
    comparison_row["metrics"].update(
        walk_transition={"posture": "abrupt_counterfactual", "forward_distance_m": -0.002},
        peak_joint_velocity_rad_s=37.03,
        failure="joint velocity cutoff",
    )
    write_report([comparison_row], tmp_path / "report")
    text = (tmp_path / "report/README.md").read_text()
    assert "only the pre-walk reference" in text
    assert "abrupt_counterfactual | False | 37.030 | -0.002 | joint velocity cutoff" in text


def test_root_report_keeps_failed_effort_and_perturbation_visible(tmp_path, comparison_row):
    comparison_row["passed"] = False
    comparison_row["manifest"]["config"]["root_error"] = {"kind": "dropout"}
    comparison_row["metrics"].update(
        root_error={"kind": "dropout"},
        frames=117,
        failure="PD command rejected",
        rejected_command={
            "violations": [
                {"joint": "left_elbow_joint", "required_nm": 26.0, "limits_nm": [-25.0, 25.0]}
            ]
        },
    )
    write_report([comparison_row], tmp_path / "report")
    text = (tmp_path / "report/README.md").read_text()
    assert "root dropout" in text
    assert "117 | PD command rejected | left_elbow_joint: 26.00 Nm outside [-25.0, 25.0]" in text
    assert "bypass the runtime's root rejection guards" in text


def test_matching_conditions_pool_seeds_without_pooling_failures_away(tmp_path, comparison_row):
    other = deepcopy(comparison_row)
    other["case"] = "seed1"
    other["manifest"]["config"]["seed"] = 1
    other["passed"] = False

    write_report([comparison_row, other], tmp_path / "report")

    assert "1/2" in (tmp_path / "report/README.md").read_text()
    assert len(json.loads((tmp_path / "report/conditions.json").read_text())) == 1


def test_endpoint_report_shows_physical_failure_and_missing_samples(tmp_path, comparison_row):
    comparison_row["passed"] = False
    comparison_row["metrics"].update(
        arrival_required=True,
        arrival={"state": "failed", "reason": "arrival timeout: body outside position tolerance"},
        final_arrival_sample={"position_errors": [0.017, 0.032], "orientation_errors": [0.1, 0.05]},
    )
    missing = deepcopy(comparison_row)
    missing["case"] = "seed1"
    missing["metrics"]["arrival"] = None
    missing["metrics"]["final_arrival_sample"] = None
    write_report([comparison_row, missing], tmp_path / "report")
    text = (tmp_path / "report/README.md").read_text()
    assert "failed | 32.00 | 5.73 | arrival timeout: body outside position tolerance" in text
    assert "seed1 | unavailable | unavailable | unavailable | missing arrival result" in text


def test_direct_runner_file_provenance_preserves_an_errored_case(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    (run / "manifest.json").write_text(
        json.dumps(
            {
                "source": {"kind": "file", "path": "/cases/recorded.py", "sha256": "a" * 64},
                "agent": {"policy": "holosoma_local", "reference_mode": "dense"},
            }
        )
    )
    (run / "results.jsonl").write_text(
        json.dumps({"case_id": "seed0", "passed": False, "error": "invalid reference"}) + "\n"
    )

    rows = read_runs([run])

    assert rows[0]["suite"] == "/cases/recorded.py"
    assert rows[0]["policy"] == "holosoma_local"
    assert rows[0]["source"]["sha256"] == "a" * 64
    assert rows[0]["error"] == "invalid reference"
