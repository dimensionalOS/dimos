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

from contextlib import suppress
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys

import click
import pytest
from typer.testing import CliRunner

from dimos.autoresearch.session import Session, Split
from dimos.autoresearch.subcommands.autoresearch import app as autoresearch_app
from dimos.core.coordination.process_lifecycle import is_pid_alive
from dimos.utils.testing.waiting import wait_until

runner = CliRunner()


def invoke(*args: str) -> str:
    result = runner.invoke(autoresearch_app, list(args), catch_exceptions=False)
    assert result.exit_code == 0, result.output
    return result.output


def test_agent_cli_compares_text_artifacts_freezes_and_exports(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    Path("evaluate.py").write_text(
        "import json, sys\n"
        "from pathlib import Path\n"
        "trial = json.load(sys.stdin)\n"
        "text = Path(trial['artifact']).read_text()\n"
        "assert Path('project-data.txt').read_text() == 'benchmark'\n"
        "Path(trial['directory'], 'report.txt').write_text(text)\n"
        "print(json.dumps({'score': len(text) + trial['index'], 'evidence': {'report': 'report.txt'}}))\n"
    )
    Path("project-data.txt").write_text("benchmark")
    invoke(
        "init",
        "session",
        "--task",
        "Shorten a message",
        "--metric",
        "characters",
        "--minimize",
        "--candidates",
        "2",
        "--dev-trials",
        "2",
        "--heldout-trials",
        "2",
        "--evaluator",
        "evaluate.py",
    )
    artifact = Path("prompt.txt")
    artifact.write_text("long text")
    assert invoke("submit", "session", str(artifact), "--hypothesis", "baseline").strip() == "1"
    artifact.write_text("short")
    invoke("submit", "session", str(artifact), "--hypothesis", "cut words")
    session = str(tmp_path / "session")
    monkeypatch.chdir(tmp_path.parent)
    invoke("run", session, "1")
    invoke("run", session, "2")
    board = json.loads(invoke("status", session))["leaderboard"]
    assert [(s["candidate"], s["dev_score"]) for s in board] == [(2, 5.5), (1, 9.5)]
    frozen = json.loads(invoke("freeze", session, "2"))["session"]
    assert (frozen["frozen_candidate"], frozen["heldout_score"]) == (2, 5.5)
    results = json.loads(invoke("results", session, "2"))
    assert [(r["split"], r["index"]) for r in results["trials"]] == [
        ("dev", 0),
        ("dev", 1),
        ("heldout", 0),
        ("heldout", 1),
    ]
    last = results["trials"][-1]
    assert (Path(last["directory"]) / last["evidence"]["report"]).read_text() == "short"
    usage = tmp_path / "usage.md"
    usage.write_text("Use the supplied text for compact replies.")
    skill = Path(
        invoke(
            "export", session, "--root", str(tmp_path / "skills"), "--instructions", str(usage)
        ).strip()
    )
    assert (skill / "assets/candidate/prompt.txt").read_text() == "short"
    assert usage.read_text() in (skill / "SKILL.md").read_text()
    assert json.loads((skill / "assets/validation.json").read_text())["heldout_score"] == 5.5


@pytest.mark.parametrize(
    ("response", "error", "message"),
    [
        ("sys.exit(7)", RuntimeError, "exited with code 7"),
        ("print('missing score')", ValueError, "invalid evaluator result"),
    ],
)
def test_evaluator_failure_keeps_output_and_index_pending(
    tmp_path, monkeypatch, response, error, message
):
    monkeypatch.chdir(tmp_path)
    invoke(
        "init",
        "s",
        "--task",
        "Measure",
        "--metric",
        "quality",
        "--dev-trials",
        "1",
        "--evaluator",
        shlex.join(
            [sys.executable, "-c", f"import sys; sys.stderr.write('missing input'); {response}"]
        ),
    )
    Path("candidate.json").write_text("{}")
    invoke("submit", "s", "candidate.json", "--hypothesis", "initial")
    previous = signal.getsignal(signal.SIGTERM)
    with pytest.raises(error, match=message):
        runner.invoke(autoresearch_app, ["run", "s", "1"], catch_exceptions=False)
    assert signal.getsignal(signal.SIGTERM) == previous
    session = Session(Path("s"))
    assert session.pending(1, "dev") == [0]
    attempt = session.candidate_dir(1) / "trials/dev-00"
    assert (attempt / "stderr.log").read_text() == "missing input"
    if error is ValueError:
        assert (attempt / "evaluation.json").read_text().strip() == "missing score"


@pytest.mark.parametrize(
    ("command", "split", "after_stop", "after_retry"),
    [("run", "dev", "idle", "idle"), ("freeze", "heldout", "frozen", "scored")],
)
def test_sigterm_stops_evaluator_group_and_retry_keeps_completed_trials(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    command: str,
    split: Split,
    after_stop: str,
    after_retry: str,
) -> None:
    monkeypatch.chdir(tmp_path)
    Path("evaluate.py").write_text(
        """import json
import os
from pathlib import Path
import subprocess
import sys

trial = json.load(sys.stdin)
if trial["index"] == 1 and not Path("ready").exists():
    worker_code = "import signal\\nsignal.alarm(30)\\nsignal.pause()"
    worker = subprocess.Popen([sys.executable, "-c", worker_code])
    Path("pids").write_text(f"{os.getpid()} {worker.pid}")
    Path("pids").rename("ready")
    worker.wait()
print(json.dumps({"score": trial["index"]}))
"""
    )
    invoke(
        "init",
        "s",
        "--task=Measure",
        "--metric=quality",
        "--evaluator=evaluate.py",
        f"--{split}-trials=2",
    )
    Path("item").write_text("baseline")
    invoke("submit", "s", "item", "--hypothesis", "baseline")
    session = Session(Path("s"))
    ready = Path("ready")
    args = [command, "s", "1"]
    cli = subprocess.Popen([sys.executable, "-m", "dimos.cli.dimos", "autoresearch", *args])
    try:
        wait_until(lambda: ready.exists() or cli.poll() is not None, timeout=15)
        assert cli.poll() is None
        evaluator, worker = map(int, ready.read_text().split())
        cli.terminate()
        assert cli.wait(timeout=10) == 128 + signal.SIGTERM
        wait_until(lambda: not is_pid_alive(evaluator) and not is_pid_alive(worker), timeout=3)
    finally:
        if cli.poll() is None:
            cli.terminate()
            try:
                cli.wait(timeout=5)
            except subprocess.TimeoutExpired:
                cli.kill()
                cli.wait()
        for marker in (ready, Path("pids")):
            if marker.exists():
                with suppress(ValueError, ProcessLookupError):
                    evaluator, worker = map(int, marker.read_text().split())
                    if is_pid_alive(evaluator) or is_pid_alive(worker):
                        os.killpg(evaluator, signal.SIGKILL)

    assert session.info().status == after_stop
    assert session.pending(1, split) == [1]
    (completed,) = session.results(1)
    with pytest.raises(RuntimeError, match="confirm_recovery"):
        invoke(*args)
    interrupted = next(a for a in session.attempts(1) if a.status == "failed")
    invoke(
        "recover",
        "s",
        "1",
        str(interrupted.trial.directory),
        "--evidence",
        "Confirmed evaluator and worker exited, no robot attached",
    )
    invoke(*args)
    first, retried = session.results(1)
    assert first == completed
    assert (retried.index, retried.score) == (1, 1.0)
    assert session.info().status == after_retry


@pytest.mark.parametrize("command", [" ", "'unterminated", "''"])
def test_init_rejects_invalid_evaluator_without_creating_session(tmp_path, command):
    directory = tmp_path / "session"
    result = runner.invoke(
        autoresearch_app,
        [
            "init",
            str(directory),
            "--task",
            "Measure",
            "--metric",
            "quality",
            "--evaluator",
            command,
        ],
    )
    assert result.exit_code == 2
    assert "--evaluator" in click.unstyle(result.output)
    assert not directory.exists()
