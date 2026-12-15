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

import hashlib
import json

import pytest

from dimos.evals.reports.reuse import CONDITIONS, Trial, compare


def _inputs() -> tuple[bytes, list[Trial]]:
    cases = {str(i): dict(group="new" if i < 80 else "regression") for i in range(84)}
    plan = json.dumps(dict(conditions=CONDITIONS, min_gain=0.1, cases=cases)).encode()
    digest = hashlib.sha256(plan).hexdigest()
    trials = [
        Trial(
            plan=digest,
            case=key,
            condition=c,
            slot=(int(key) + i) % 4,
            passed=c == "both" or int(key) >= 80,
            wall_s=2,
            details={},
        )
        for key in cases
        for i, c in enumerate(CONDITIONS)
    ]
    return plan, trials


def test_only_complete_matched_evidence_can_support_replacement() -> None:
    plan, rows = _inputs()
    result = compare(plan, rows)
    assert result["decision"] == "accept"
    assert result["new"]["paired"]["both-guidance"]["wins"] == 80
    assert result["wall_s"]["code"] == 168
    assert compare(plan, rows[:-1])["decision"] == "inconclusive"
    rows[-1].passed = None
    assert compare(plan, rows)["missing"] == [("83", "both")]
    rows[-1].passed = False
    assert compare(plan, rows)["decision"] == "reject"


def test_identical_programs_do_not_prove_a_gain() -> None:
    plan, rows = _inputs()
    for row in rows:
        row.passed = True
    assert compare(plan, rows)["decision"] == "reject"
    rows[0].slot, rows[1].slot = rows[1].slot, rows[0].slot
    with pytest.raises(ValueError, match="Unbalanced"):
        compare(plan, rows)


def test_reject_changed_plan_or_duplicated_results() -> None:
    plan, rows = _inputs()
    with pytest.raises(ValueError, match="changed plan"):
        compare(plan + b" ", rows)
    with pytest.raises(ValueError, match="Repeated"):
        compare(plan, [*rows, rows[-1]])
