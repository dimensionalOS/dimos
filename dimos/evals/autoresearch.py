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

"""Use a DimOS eval suite as an existing autoresearch CommandEvaluator.

Reads the framework's Trial JSON on stdin and writes Evaluation JSON on stdout.
The framework owns candidate versions, budgets and freeze/heldout policy; evals
owns environments, trials and grading. A child process captures native stdout
without polluting the JSON contract or changing the caller's Python environment.
"""

import argparse
from collections.abc import Sequence
from dataclasses import asdict, replace
import importlib
import json
from pathlib import Path
import subprocess
import sys
from typing import Any

from dimos.autoresearch.artifact import digest
from dimos.evals.cli import agent_class, agent_kwargs, run_provenance
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase, Outcome


def select_case(cases: Sequence[EvalCase], split: str, index: int) -> EvalCase:
    if split not in ("dev", "heldout") or type(index) is not int or index < 0:
        raise ValueError("Trial requires dev/heldout and a nonnegative integer index")
    if any({"dev", "heldout"} <= case.tags for case in cases):
        raise ValueError("A case cannot belong to both development and heldout")
    selected = [case for case in cases if split in case.tags]
    if index >= len(selected):
        raise ValueError(f"Trial index {index} exceeds the {len(selected)} declared {split} cases")
    return selected[index]


def evaluate(
    request: dict[str, Any],
    *,
    suite: str,
    agent: str,
    artifact_field: str,
    overrides: Sequence[str] = (),
) -> dict[str, Any]:
    artifact = Path(request["artifact"])
    directory = Path(request["directory"])
    if not artifact.is_absolute() or not directory.is_absolute() or not artifact.is_file():
        raise ValueError(
            "Trial artifact and output directory must be absolute; artifact must exist"
        )
    case = select_case(importlib.import_module(suite).SUITE, request["split"], request["index"])
    options = agent_kwargs(overrides)
    if artifact_field in options or any("=" not in item for item in overrides):
        raise ValueError("Use --set field=value only for non-artifact subject settings")
    payload = digest(artifact)
    subject = agent_class(agent)(**options, **{artifact_field: artifact})
    files: dict[str, Any] = {}

    def grade(outcome: Outcome) -> float:
        score = case.grade(outcome)
        # The subject has stopped. Hash the actual recording and grade inputs,
        # including those which must never be handed to the subject.
        for key, path in outcome.artifacts.items():
            files[key] = {
                "path": str(path.absolute()),
                "sha256": digest(path) if path.is_file() else None,
            }
        return score

    runner = EvalRunner(out_dir=directory / "evals", strict=True)
    source = {
        "kind": "autoresearch_command",
        "suite": suite,
        "split": request["split"],
        "index": request["index"],
        "artifact_field": artifact_field,
        "artifact_sha256": payload,
    }
    provenance = run_provenance(source, agent, {**options, artifact_field: str(artifact)})
    result = runner.run([replace(case, grade=grade)], subject, provenance=provenance)[0]
    if digest(artifact) != payload:
        raise RuntimeError("The candidate changed during evaluation")
    if result.error:
        # Infrastructure errors remain unresolved attempts in Session until
        # stop/reset recovery; they are not measured candidate failures.
        raise RuntimeError(
            f"Evaluation infrastructure failed: {result.error}; see {runner.run_dir}"
        )
    return {
        "score": result.score,
        "note": f"{result.case_id}: {'passed' if result.passed else 'failed'}",
        "evidence": {
            "run_dir": str(runner.run_dir),
            "result": asdict(result),
            "artifacts": files,
            "artifact_sha256": payload,
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True)
    parser.add_argument("--agent", required=True)
    parser.add_argument("--artifact-field", default="candidate")
    parser.add_argument(
        "--set", dest="overrides", action="append", default=[], metavar="FIELD=VALUE"
    )
    parser.add_argument("--request", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--result", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.request is not None:
        if args.result is None:
            parser.error("--request requires --result")
        result = evaluate(
            json.loads(args.request.read_text()),
            suite=args.suite,
            agent=args.agent,
            artifact_field=args.artifact_field,
            overrides=args.overrides,
        )
        args.result.write_text(json.dumps(result, allow_nan=False) + "\n")
        return
    request = json.load(sys.stdin)
    directory = Path(request["directory"])
    if not directory.is_absolute() or not directory.is_dir():
        raise ValueError("Trial directory must be an existing absolute path")
    request_path, result_path = directory / "eval-request.json", directory / "eval-result.json"
    request_path.write_text(json.dumps(request, allow_nan=False) + "\n")
    log_path = directory / "eval.log"
    with log_path.open("wb") as log:
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "dimos.evals.autoresearch",
                "--suite",
                args.suite,
                "--agent",
                args.agent,
                "--artifact-field",
                args.artifact_field,
                *(f"--set={value}" for value in args.overrides),
                "--request",
                str(request_path),
                "--result",
                str(result_path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=False,
        )
    if completed.returncode:
        raise RuntimeError(f"Eval subprocess exited {completed.returncode}; see {log_path}")
    sys.stdout.write(result_path.read_text())


if __name__ == "__main__":
    main()
