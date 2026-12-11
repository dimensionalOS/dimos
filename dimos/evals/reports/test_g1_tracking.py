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

import json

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
