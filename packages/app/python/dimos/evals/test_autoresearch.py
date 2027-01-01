# Copyright 2026-2027 Dimensional Inc.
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
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

from dimos.autoresearch.artifact import digest
from dimos.evals.agents.base import EvalSubject, SubjectConfig
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.autoresearch import (
    archive_evidence,
    evaluate,
    load_cases as load_suite,
    physical_verdicts,
    regrade,
    select_case,
)
from dimos.evals.environments.base import Environment
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, EvalResult, RunningEnvironment


class CommandTestEnvironment(Environment):
    def start(self, modules, *, requires_mcp=False):
        # Native libraries write directly to fd 1, bypassing redirect_stdout.
        os.write(1, b"native evaluator output\n")
        return RunningEnvironment(mcp_url="", streams=(), artifacts={})


class CommandTestSubjectConfig(SubjectConfig):
    candidate: Path


class CommandTestSubject(EvalSubject):
    config: CommandTestSubjectConfig

    def __init__(self, *, trial=None, **kwargs):
        if trial is not None:
            kwargs["candidate"] = trial.artifact
        super().__init__(**kwargs)

    def run(self, inputs, env, run_dir, *, timeout_s):
        trajectory = TrajectoryBuilder(inputs, name="command-test", model="fixture")
        trajectory.step(
            message=self.config.candidate.read_text(),
            request=run_dir / "request",
            response=run_dir / "response",
        )
        return trajectory.build("answer")


# Importable by the real command subprocess; no network, hardware or model.
SUITE = [
    EvalCase(
        id=split,
        inputs=expected,
        environment=CommandTestEnvironment(),
        grade=lambda outcome, expected=expected: float(outcome.trajectory.final_answer == expected),
        tags=frozenset({split}),
    )
    for split, expected in (("dev", "42"), ("heldout", "43"))
]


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


@pytest.mark.parametrize("split,score", [("dev", 1.0), ("heldout", 0.0)])
def test_command_stdout_is_one_evaluation_despite_native_output(tmp_path, split, score):
    artifact = tmp_path / "candidate.txt"
    artifact.write_text("42")
    request = {
        "task": "answer",
        "artifact": str(artifact),
        "directory": str(tmp_path),
        "split": split,
        "index": 0,
    }
    completed = subprocess.run(
        [
            sys.executable,
            "-m",
            "dimos.evals.autoresearch",
            "--suite",
            "dimos.evals.test_autoresearch",
            "--agent",
            "dimos.evals.test_autoresearch",
        ],
        input=json.dumps(request),
        capture_output=True,
        text=True,
        check=True,
        timeout=20,
    )
    measurement = json.loads(completed.stdout)
    assert measurement["score"] == score
    path = tmp_path / "plan.json"
    path.write_text("[]")
    with pytest.raises(ValueError, match="changed"):
        load_suite("dimos.evals.test_autoresearch", path, "0" * 64)
    evidence = measurement["evidence"]
    case = select_case(SUITE, split, 0)
    assert regrade(case, evidence) == score
    other = select_case(SUITE, "heldout" if split == "dev" else "dev", 0)
    with pytest.raises(ValueError, match="grader differs"):
        regrade(replace(case, grade=other.grade), evidence)
    with pytest.raises(ValueError, match="grader differs"):
        regrade(replace(case, grade=lambda _: score), evidence)
    archived = archive_evidence(evidence, tmp_path / "receipt")
    new = archived.parent.rename(tmp_path / "moved") / archived.name
    Path(evidence["trajectory"]["path"]).write_text("{}")
    assert regrade(case, new) == score
    with pytest.raises(ValueError, match="modified"):
        archive_evidence(evidence, tmp_path / "damaged")
    assert not (tmp_path / "damaged" / "evidence.json").exists()
    changed = json.loads(new.read_text())
    changed["trajectory"]["path"] = "../original.json"
    new.write_text(json.dumps(changed))
    with pytest.raises(ValueError, match="Invalid candidate payload"):
        regrade(case, new)
    with pytest.raises(ValueError, match="modified"):
        regrade(case, evidence)
    assert measurement["evidence"]["result"]["case_id"] == split
    assert "native evaluator output" in (tmp_path / "eval.log").read_text()
    assert Path(measurement["evidence"]["run_dir"]).is_dir()


def test_subject_settings_are_pinned_and_never_replace_the_artifact(command_trial):
    request, runner = command_trial
    runner.run.return_value = [EvalResult(case_id="dev", score=1, passed=True)]
    options = dict(suite="suite", agent="agent", artifact_field="bundle")
    result = evaluate(request, **options, overrides=["locomotion=sonic"])
    recorded = runner.run.call_args.kwargs["provenance"]
    assert recorded["agent"]["kwargs"]["locomotion"] == "sonic"
    assert recorded["source"]["artifact_sha256"] == result["evidence"]["artifact_sha256"]
    with pytest.raises(ValueError, match="non-artifact"):
        evaluate(request, **options, overrides=["bundle=other"])
    runner.run.assert_called_once()


def batch_verdicts(outcome):
    name = outcome.trajectory.final_answer
    return {"cube": name == "42", "cylinder": True}


def load_cases(data):
    assert data == b"batch"
    return [
        replace(
            SUITE[0],
            grade=lambda outcome: sum(batch_verdicts(outcome).values()) / 2,
            verdicts=batch_verdicts,
        ),
        SUITE[1],
    ]


def test_aggregate_without_matching_evidence_is_rejected(mocker):
    outcome = mocker.Mock()
    with pytest.raises(ValueError, match="Fractional"):
        physical_verdicts(SUITE[0], outcome, 0.95)
    outcome.trajectory.final_answer = "41"
    with pytest.raises(ValueError, match="disagree"):
        physical_verdicts(load_cases(b"batch")[0], outcome, 1)


def test_bound_trial_preserves_index_directory_and_plan(tmp_path):
    artifact = tmp_path / "answer"
    artifact.write_text("41")
    plan = tmp_path / "plan"
    plan.write_bytes(b"batch")
    request = {
        "task": "answer",
        "artifact": str(artifact),
        "directory": str(tmp_path),
        "split": "dev",
        "index": 0,
    }
    suite = "dimos.evals.test_autoresearch"
    result = evaluate(
        request,
        suite=suite,
        agent=suite,
        artifact_field="candidate",
        bind_trial=True,
        plan=plan,
        plan_sha256=digest(plan),
    )
    evidence = result["evidence"]
    assert evidence["result"]["verdicts"] == {"cube": False, "cylinder": True}
    assert evidence["plan_sha256"] == digest(plan)
    assert Path(evidence["run_dir"]).is_relative_to(tmp_path / "evals")
    assert regrade(load_cases(b"batch")[0], evidence) == 0.5
