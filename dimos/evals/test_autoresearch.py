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

from dataclasses import replace
from types import SimpleNamespace

import pytest

from dimos.evals.autoresearch import evaluate, select_case
from dimos.evals.environments.base import Environment
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, EvalResult


@pytest.fixture
def cases(mocker):
    environment = mocker.Mock(spec=Environment)
    return [
        EvalCase(
            id=split,
            inputs="task",
            environment=environment,
            grade=lambda _: 0.0,
            tags=frozenset({split}),
        )
        for split in ("dev", "heldout")
    ]


def test_split_selection_never_substitutes_a_development_case(cases):
    assert select_case(cases, "heldout", 0).id == "heldout"
    with pytest.raises(ValueError, match="exceeds"):
        select_case(cases, "heldout", 1)
    with pytest.raises(ValueError, match="both"):
        select_case([replace(cases[0], tags=frozenset({"dev", "heldout"}))], "dev", 0)


@pytest.mark.parametrize("split,index", [("train", 0), ("dev", -1), ("heldout", True)])
def test_invalid_split_or_index_is_not_coerced(cases, split, index):
    with pytest.raises(ValueError):
        select_case(cases, split, index)


@pytest.fixture
def command_trial(tmp_path, mocker, cases):
    artifact = tmp_path / "candidate.json"
    artifact.write_text("{}")
    request = {
        "task": "task",
        "artifact": str(artifact),
        "directory": str(tmp_path),
        "split": "dev",
        "index": 0,
    }
    runner = mocker.Mock(spec=EvalRunner)
    runner.run_dir = tmp_path / "evals"
    mocker.patch("dimos.evals.autoresearch.EvalRunner", return_value=runner)
    mocker.patch("dimos.evals.autoresearch.agent_class", return_value=mocker.Mock())
    mocker.patch(
        "dimos.evals.autoresearch.importlib.import_module",
        return_value=SimpleNamespace(SUITE=cases),
    )
    return request, runner


def test_measured_failure_remains_a_score_with_evidence(command_trial):
    request, runner = command_trial
    runner.run.return_value = [
        EvalResult(case_id="dev", score=0, passed=False, final_answer="no grasp")
    ]
    result = evaluate(request, suite="suite", agent="agent", artifact_field="candidate")
    assert result["score"] == 0
    assert result["evidence"]["result"]["final_answer"] == "no grasp"


def test_infrastructure_error_is_retryable_not_a_candidate_failure(command_trial):
    request, runner = command_trial
    runner.run.return_value = [EvalResult(case_id="dev", error="missing model")]
    with pytest.raises(RuntimeError, match="missing model"):
        evaluate(request, suite="suite", agent="agent", artifact_field="candidate")
