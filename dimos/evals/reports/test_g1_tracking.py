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
