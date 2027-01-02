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

from __future__ import annotations

from collections.abc import Sequence
import json
from pathlib import Path
from typing import Any

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main as app
from dimos.evals import cli, runner as runner_module, suites
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.lib.trajectory_builder import TrajectoryBuilder
from dimos.evals.agents.pi import PiAdapter
from dimos.evals.cli import run_provenance
from dimos.evals.environments.base import Environment
from dimos.evals.runner import EvalRunner
from dimos.evals.scorers import human
from dimos.evals.suites import examples
from dimos.evals.types import EvalCase, RunningEnvironment, Trajectory

SUITE_MODULE = "dimos.evals.suites.examples"
AGENT_MODULE = "dimos.evals.agents.question_answer"


class FailingEnvironment(Environment):
    def preflight(self, agent: EvalSubject) -> None:
        raise RuntimeError("offline preflight")

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        raise AssertionError("invalid test setup: execution reached")


class StaticEnvironment(Environment):
    """Starts nothing and produces no artifacts."""

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        return RunningEnvironment(mcp_url="", streams=(), artifacts={})


class StaticAgent(EvalSubject):
    """Replies with one canned answer."""

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        trajectory = TrajectoryBuilder(inputs, name="static", model="static")
        trajectory.step(message="42", request=run_dir / "r", response=run_dir / "s")
        return trajectory.build("answer")


def _case(case_id: str, tag: str = "image") -> EvalCase:
    """A case that errors in preflight and never runs."""
    return EvalCase(
        id=case_id,
        inputs="?",
        environment=FailingEnvironment(),
        grade=lambda outcome: 1.0,
        tags=frozenset({tag}),
    )


def _scored(case_id: str, score: float) -> EvalCase:
    """A case the static agent completes, graded with a fixed score."""
    return EvalCase(
        id=case_id, inputs="?", environment=StaticEnvironment(), grade=lambda outcome: score
    )


@pytest.fixture
def cli_out_dir(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    out_dir = tmp_path / "evals"

    class LocalEvalRunner(EvalRunner):
        def __init__(self, **kwargs: Any) -> None:
            super().__init__(out_dir=out_dir, **kwargs)

    monkeypatch.setattr(runner_module, "EvalRunner", LocalEvalRunner)
    return out_dir


def test_agent_provenance_redacts_secrets_and_unserializable_values() -> None:
    provenance = run_provenance(
        {"kind": "suite_module", "value": "suite"},
        "agent",
        {"config": {"api_key": "never-write-me"}, "runtime": object()},
    )

    assert provenance["agent"]["kwargs"] is None
    assert provenance["agent"]["unavailable_reason"]
    assert "never-write-me" not in json.dumps(provenance)


def test_list_cli_discovers_nested_suites_without_importing_them(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    for relative in (
        "go2_smoke.py",
        "pointcloud/dataset/clearance.py",
        "pointcloud/lib/generate.py",
        "pointcloud/dataset/test_clearance.py",
        "_private.py",
    ):
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("raise AssertionError('listing must not import suites')\n")
    monkeypatch.setattr(suites, "__path__", [str(tmp_path)])

    result = CliRunner().invoke(app, ["evals", "list"])

    assert result.exit_code == 0
    assert result.stdout.splitlines() == [
        "dimos.evals.suites.go2_smoke",
        "dimos.evals.suites.pointcloud.dataset.clearance",
    ]


def test_run_cli_records_exact_selection_and_agent_inputs(
    monkeypatch: pytest.MonkeyPatch, cli_out_dir: Path
) -> None:
    monkeypatch.setattr(
        examples,
        "SUITE",
        [_case("ignored", "other"), _case("case-a"), _case("case-b"), _case("limited")],
    )

    result = CliRunner().invoke(
        app,
        [
            "evals",
            "run",
            SUITE_MODULE,
            "--agent",
            AGENT_MODULE,
            "--set",
            "model=test-model",
            "--set",
            "frames_per_stream=8",
            "--tags",
            "image",
            "--limit",
            "2",
        ],
    )

    assert result.exit_code == 1, result.output  # every selected case errors in preflight
    run_dir = next(cli_out_dir.glob("run-*"))
    manifest = json.loads((run_dir / "manifest.json").read_text())
    assert manifest["source"] == {"kind": "suite_module", "value": SUITE_MODULE}
    assert manifest["selection"] == {
        "tags": ["image"],
        "limit": 2,
        "case_ids": ["case-a", "case-b"],
    }
    assert manifest["agent"] == {
        "module": AGENT_MODULE,
        "kwargs": {"model": "test-model", "frames_per_stream": 8},
    }
    assert not (run_dir / "case-a").exists(), "preflight-only cases have no case directory"


def test_provenance_retains_numeric_output_limit() -> None:
    kwargs = {"model": "gpt-6-astra", "max_output_tokens": 4096}
    provenance = run_provenance({"kind": "suite_module"}, "dimos.evals.agents.pi", kwargs)
    assert provenance["agent"]["kwargs"] == kwargs
    kept = {"max_output_tokens": 1, "excluded_keywords": ["dimos"], "prompt_cache_key": "k"}
    assert (
        run_provenance({}, "agent", kept)["agent"]["kwargs"] is None
    )  # "..._key" is a secret name
    assert (
        run_provenance({}, "agent", {"excluded_keywords": ["dimos"]})["agent"]["kwargs"] is not None
    )
    assert run_provenance({}, "agent", {"api_key": "sk-x"})["agent"]["kwargs"] is None
    for camel in ("clientSecret", "accessToken", "myApiKey", "databasePassword"):
        assert run_provenance({}, "agent", {camel: "x"})["agent"]["kwargs"] is None, camel


@pytest.mark.parametrize("allowed,expected", [("bash, grep", ["bash", "grep"]), ("", [])])
def test_allow_cli_reaches_agent_and_manifest(
    allowed: str, expected: list[str], monkeypatch: pytest.MonkeyPatch, cli_out_dir: Path
) -> None:
    seen: list[EvalSubject] = []

    class CapturedPi(PiAdapter):
        def __init__(self, **kwargs: Any) -> None:
            super().__init__(**kwargs)
            seen.append(self)

    monkeypatch.setattr(cli, "agent_class", lambda _: CapturedPi)
    monkeypatch.setattr(examples, "SUITE", [_case("case")])
    result = CliRunner().invoke(
        app,
        [
            "evals",
            "run",
            SUITE_MODULE,
            "--agent",
            "dimos.evals.agents.pi",
            "--allow",
            allowed,
        ],
    )
    assert result.exit_code == 1, result.output  # the case errors in preflight
    assert seen[0].config.allowed_tools == tuple(expected)
    manifest = json.loads(next(cli_out_dir.glob("run-*/manifest.json")).read_text())
    assert manifest["agent"]["kwargs"]["allowed_tools"] == expected


@pytest.mark.parametrize(
    "args",
    [
        ["--allow", "bash,,grep"],
        ["--allow", "bash,bash"],
        ["--allow", "bash", "--set", "allowed_tools=[]"],
    ],
)
def test_allow_cli_rejects_ambiguous_input(args: list[str], cli_out_dir: Path) -> None:
    result = CliRunner().invoke(
        app,
        [
            "evals",
            "run",
            SUITE_MODULE,
            "--agent",
            AGENT_MODULE,
            *args,
        ],
    )
    assert result.exit_code == 2
    assert not cli_out_dir.exists()


def test_exclude_cli_reaches_agent_lowercased(
    monkeypatch: pytest.MonkeyPatch, cli_out_dir: Path
) -> None:
    seen: list[EvalSubject] = []

    class CapturedPi(PiAdapter):
        def __init__(self, **kwargs: Any) -> None:
            super().__init__(**kwargs)
            seen.append(self)

    monkeypatch.setattr(cli, "agent_class", lambda _: CapturedPi)
    monkeypatch.setattr(examples, "SUITE", [_case("case")])
    result = CliRunner().invoke(
        app,
        [
            "evals",
            "run",
            SUITE_MODULE,
            "--agent",
            "dimos.evals.agents.pi",
            "--exclude",
            "DimOS, dimensionalOS",
        ],
    )
    assert result.exit_code == 1, result.output  # the case errors in preflight
    assert seen[0].config.excluded_keywords == ("dimos", "dimensionalos")
    manifest = json.loads(next(cli_out_dir.glob("run-*/manifest.json")).read_text())
    assert manifest["agent"]["kwargs"]["excluded_keywords"] == ["DimOS", "dimensionalOS"]


@pytest.mark.parametrize(
    "args",
    [["--exclude", "dimos", "--set", "excluded_keywords=[]"], ["--exclude", "dim os"]],
)
def test_exclude_cli_rejects_bad_input(args: list[str], cli_out_dir: Path) -> None:
    result = CliRunner().invoke(
        app, ["evals", "run", SUITE_MODULE, "--agent", "dimos.evals.agents.pi", *args]
    )
    assert result.exit_code != 0


def test_only_a_run_without_help_is_a_pass(
    monkeypatch: pytest.MonkeyPatch, cli_out_dir: Path
) -> None:
    environment, grade = StaticEnvironment(), human("pick the cup")
    # Any score would reach this threshold.
    cases = [
        EvalCase(id=name, inputs="?", environment=environment, grade=grade, threshold=0.0)
        for name in ("alone", "helped", "missed", "unsure")
    ]
    monkeypatch.setattr(cli, "agent_class", lambda _: StaticAgent)
    monkeypatch.setattr(examples, "SUITE", cases)
    command = ["evals", "run", SUITE_MODULE, "--agent", AGENT_MODULE]
    result = CliRunner().invoke(app, command, input="a\nh\nn\nu\n")

    assert result.exit_code == 1, result.output  # one case was not measured
    run_dir = next(cli_out_dir.glob("run-*"))
    rows = [json.loads(line) for line in (run_dir / "results.jsonl").read_text().splitlines()]
    assert [(row["case_id"], row["score"]) for row in rows] == [
        ("alone", 1.0),
        ("helped", 0.0),
        ("missed", 0.0),
        ("unsure", 0.0),
    ]
    assert [(row["operator_answer"], row["passed"], bool(row["error"])) for row in rows] == [
        ("yes_without_help", True, False),
        ("yes_with_help", False, False),
        ("no", False, False),
        ("couldnt_tell", False, True),
    ]
    summary = json.loads((run_dir / "summary.json").read_text())
    assert summary["mean_score"] == 1 / 3
    assert (summary["pass_rate"], summary["helped"], summary["unknown"]) == (1 / 3, 1, 1)
    assert "helped 1 | couldn't tell 1" in result.output


@pytest.mark.parametrize(
    "combine",
    [lambda answer: answer and 1.0, lambda answer: answer or 1.0],
    ids=["and", "or"],
)
def test_a_score_cannot_outvote_the_operator(
    combine: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr("builtins.input", lambda question="": "n")
    case = EvalCase(
        id="cup",
        inputs="?",
        environment=StaticEnvironment(),
        grade=lambda outcome: combine(human("pick the cup")(outcome)),
    )
    result = EvalRunner(out_dir=tmp_path).run([case], StaticAgent())[0]
    assert "whole grade" in result.error and not result.passed


@pytest.mark.parametrize(
    "cases,args,statuses,exit_code",
    [
        ([_scored("pass", 1.0)], [], ["PASS"], 0),
        ([_scored("pass", 1.0), _scored("fail", 0.0)], [], ["PASS", "fail"], 0),
        ([_scored("pass", 1.0), _case("error")], [], ["PASS", "ERROR"], 1),
        ([_scored("pass", 1.0), _scored("nan", float("nan"))], [], ["PASS", "ERROR"], 1),
        ([_scored("pass", 1.0)], ["--tags", "nav"], [], 1),
    ],
    ids=["all-pass", "failed-case-is-a-measurement", "errored-case", "nan", "nothing-selected"],
)
def test_run_cli_exit_status(
    cases: list[EvalCase],
    args: list[str],
    statuses: list[str],
    exit_code: int,
    monkeypatch: pytest.MonkeyPatch,
    cli_out_dir: Path,
) -> None:
    monkeypatch.setattr(cli, "agent_class", lambda _: StaticAgent)
    monkeypatch.setattr(examples, "SUITE", cases)

    result = CliRunner().invoke(app, ["evals", "run", SUITE_MODULE, "--agent", AGENT_MODULE, *args])

    assert result.exit_code == exit_code, result.output
    run_dir = next(cli_out_dir.glob("run-*"))
    lines = result.output.splitlines()
    assert [line.split()[0] for line in lines[: len(statuses)]] == statuses
    assert lines[-1].endswith(str(run_dir)), "the summary is printed before the exit status"
    assert json.loads((run_dir / "summary.json").read_text())["n"] == len(statuses)
    assert len((run_dir / "results.jsonl").read_text().splitlines()) == len(statuses)


def test_docker_says_it_needs_a_checkout_and_writes_nothing(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: Any
) -> None:
    # An installed package: there is no docker/evals/compose.yaml next to the code.
    monkeypatch.delenv("COMPOSE_FILE", raising=False)
    monkeypatch.setattr("dimos.constants.DIMOS_PROJECT_ROOT", tmp_path)
    docker = mocker.patch.object(cli.subprocess, "run")

    result = CliRunner().invoke(
        app, ["evals", "run", SUITE_MODULE, "--agent", AGENT_MODULE, "--docker"]
    )

    assert result.exit_code == 2
    assert "needs a DimOS source checkout" in result.output
    assert list(tmp_path.iterdir()) == []
    docker.assert_not_called()


def test_docker_uses_the_first_explicit_compose_file_as_its_project(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: Any
) -> None:
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("dimos.constants.DIMOS_PROJECT_ROOT", tmp_path / "install")
    project = tmp_path / "worker"
    project.mkdir()
    (project / "compose.yaml").write_text("services: {worker: {image: worker}}")
    (project / "gpu.yaml").write_text("services: {}")
    monkeypatch.setenv("COMPOSE_PATH_SEPARATOR", ",")
    monkeypatch.setenv("COMPOSE_FILE", "worker/compose.yaml,worker/gpu.yaml")
    monkeypatch.setenv("EVAL_RUNS_DIR", "./results")
    docker = mocker.patch.object(cli.subprocess, "run")

    result = CliRunner().invoke(
        app, ["evals", "run", SUITE_MODULE, "--agent", AGENT_MODULE, "--docker"]
    )

    assert result.exit_code == 0, result.output
    assert docker.call_args.args[0][:3] == ["docker", "compose", "run"]
    assert (project / "results" / "dimos" / "runs").is_dir()
    assert not (tmp_path / "install").exists()
