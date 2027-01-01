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

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from dimos.autoresearch.artifact import RuntimeRequirements, digest, open_candidate, pack_candidate
from dimos.autoresearch.session import Budget, Evaluation, Session, SessionInfo, TrainingRun, Trial
from dimos.autoresearch.skill import export_artifact


@pytest.fixture
def session(tmp_path: Path) -> Session:
    return Session.create(
        tmp_path / "research",
        SessionInfo(
            task="Find a smaller encoding",
            experiment="test",
            metric="bytes",
            direction="minimize",
            budget=Budget(max_candidates=2, dev_trials=2, heldout_trials=3),
        ),
    )


def test_snapshot_budget_and_numeric_leaderboard(session: Session) -> None:
    first = session.submit("candidate.bin", b"\x00\xff", "baseline")
    second = session.submit("candidate.bin", b"\xff", "omit padding")

    def size(trial: Trial) -> Evaluation:
        return Evaluation(score=trial.artifact.stat().st_size + trial.index)

    session.evaluate(first, "dev", size)
    assert session.leaderboard()[-1].dev_score is None
    session.evaluate(second, "dev", size)

    (session.artifact(first).parent / "__pycache__").mkdir()
    other = Session(session.dir)
    assert other.artifact(first).read_bytes() == b"\x00\xff"
    assert [(s.candidate, s.dev_score) for s in other.leaderboard()] == [
        (second, 1.5),
        (first, 2.5),
    ]
    with pytest.raises(RuntimeError, match="budget"):
        other.submit("another", b"", "too late")
    with pytest.raises(RuntimeError, match="call freeze"):
        other.evaluate(second, "heldout", size)


def test_resume_interrupted_heldout_without_reusing_evidence_or_rescoring(session: Session) -> None:
    candidate = session.submit("answer.txt", b"plain text", "baseline")
    alternate = session.submit("answer.txt", b"different", "alternate")
    session.freeze(candidate)

    def fails_on_second(trial: Trial) -> Evaluation:
        (trial.directory / "partial").touch()
        if trial.index == 1:
            raise RuntimeError("evaluator unavailable")
        return Evaluation(score=-3)

    with pytest.raises(RuntimeError, match="unavailable"):
        session.evaluate(candidate, "heldout", fails_on_second)
    assert [r.score for r in session.results(candidate)] == [-3]
    assert session.info().status == "frozen"
    other = Session(session.dir)
    with pytest.raises(RuntimeError, match="frozen"):
        other.freeze(alternate)
    with pytest.raises(RuntimeError, match="frozen"):
        other.submit("third", b"", "late")
    with pytest.raises(RuntimeError, match="frozen"):
        other.evaluate(candidate, "dev", fails_on_second)

    indexes = []

    def resumed(trial: Trial) -> Evaluation:
        assert not (trial.directory / "partial").exists()
        indexes.append(trial.index)
        return Evaluation(score=0, note="measured")

    other.freeze(candidate)
    with pytest.raises(RuntimeError, match="Unresolved evaluation"):
        other.evaluate(candidate, "heldout", resumed)
    assert indexes == []
    failed = [a for a in other.attempts(candidate) if a.status == "failed"]
    assert len(failed) == 1
    assert failed[0].error == "RuntimeError: evaluator unavailable"
    assert failed[0].wall_seconds >= 0
    other.confirm_recovery(
        candidate,
        failed[0].trial.directory,
        "Isolated evaluator exited; no hardware resources were acquired",
    )
    other.evaluate(candidate, "heldout", resumed)
    other.evaluate(candidate, "heldout", resumed)
    assert indexes == [1, 2]
    assert (session.info().status, session.info().heldout_score) == ("scored", -1)


def test_running_evaluation_excludes_other_writers_but_allows_status(session: Session) -> None:
    candidate = session.submit("data", b"", "baseline")
    other = Session(session.dir)

    def measure(trial: Trial) -> Evaluation:
        assert other.info().status == "running"
        with pytest.raises(RuntimeError, match="in progress"):
            other.freeze(candidate)
        with pytest.raises(RuntimeError, match="in progress"):
            other.evaluate(candidate, "dev", measure)
        return Evaluation(score=trial.index)

    session.evaluate(candidate, "dev", measure)
    assert session.info().status == "idle"


def test_library_note_survives_reopen(session: Session) -> None:
    note = session.note("Remove padding", "Keep trailing bytes only for partial blocks.")
    assert [note] == Session(session.dir).library()
    assert note.read_text().startswith("# Remove padding\n")


def test_portable_bundle_uses_existing_freeze_and_trial_lifecycle(session, tmp_path):
    payload = tmp_path / "program.txt"
    payload.write_text("measured payload")
    contract = tmp_path / "contract.json"
    contract.write_text('{"period_s":0.02}')
    expected = contract.read_bytes()
    archive = tmp_path / "candidate.zip"
    pack_candidate(
        archive,
        {"program.txt": payload, "contract.json": contract},
        runtime="test/v1",
        entrypoint="program.txt",
        contract="contract.json",
        requirements=RuntimeRequirements.installed("pydantic"),
        source_revision="a" * 40,
    )
    candidate = session.submit(archive.name, archive.read_bytes(), "portable candidate")
    payload.unlink()
    contract.unlink()
    archive.unlink()

    def evaluate(trial):
        with open_candidate(trial.artifact, runtime="test/v1", contract=expected) as resolved:
            assert resolved.entrypoint.read_text() == "measured payload"
            return Evaluation(score=1, evidence={"runtime": resolved.manifest.runtime})

    session.evaluate(candidate, "dev", evaluate)
    session.freeze(candidate)
    Session(session.dir).evaluate(candidate, "heldout", evaluate)
    assert session.info().heldout_score == 1
    assert len(session.results(candidate)) == 5


def test_uncertain_stop_blocks_other_candidates_and_retains_failure(session):
    first = session.submit("first", b"", "baseline")
    second = session.submit("second", b"", "alternative")

    def interrupted(trial):
        (trial.directory / "partial-evidence.txt").write_text("last observation")
        raise KeyboardInterrupt("stop was not confirmed")

    with pytest.raises(KeyboardInterrupt):
        session.evaluate(first, "dev", interrupted)
    attempt = session.attempts(first)[0]
    with pytest.raises(RuntimeError, match="Unresolved evaluation"):
        Session(session.dir).evaluate(second, "dev", lambda _: Evaluation(score=1))
    with pytest.raises(RuntimeError, match="Unresolved evaluation"):
        session.freeze(second)
    assert session.info().frozen_candidate is None
    with pytest.raises(ValueError, match="stop/reset evidence"):
        session.confirm_recovery(first, attempt.trial.directory, " ")
    with pytest.raises(ValueError, match="Choose an unresolved"):
        session.confirm_recovery(second, attempt.trial.directory, "wrong candidate")
    assert (attempt.trial.directory / "partial-evidence.txt").read_text() == "last observation"
    session.confirm_recovery(
        first, attempt.trial.directory, "Executor stopped; simulated reset verified"
    )
    session.evaluate(second, "dev", lambda _: Evaluation(score=1))
    recovered = session.attempts(first)[0]
    assert recovered.status == "recovered"
    assert recovered.error == "KeyboardInterrupt: stop was not confirmed"


def test_abrupt_exit_leaves_a_receipt_that_blocks_replay(session):
    candidate = session.submit("candidate", b"", "baseline")
    completed = subprocess.run(
        [
            sys.executable,
            "-c",
            "import os,sys; from pathlib import Path; from dimos.autoresearch.session import Session; Session(Path(sys.argv[1])).evaluate(1, 'dev', lambda _: os._exit(17))",
            str(session.dir),
        ],
        env=dict(os.environ),
        check=False,
    )
    assert completed.returncode == 17
    attempt = Session(session.dir).attempts(candidate)[0]
    assert attempt.status == "running"
    with pytest.raises(RuntimeError, match="Unresolved evaluation"):
        Session(session.dir).evaluate(candidate, "dev", lambda _: Evaluation(score=1))


def test_changed_candidate_cannot_be_frozen_or_scored(session: Session) -> None:
    number = session.submit("policy", b"before", "baseline")

    def mutate(trial: Trial) -> Evaluation:
        trial.artifact.chmod(0o644)
        trial.artifact.write_bytes(b"after")
        return Evaluation(score=1)

    with pytest.raises(ValueError, match="digest changed"):
        session.evaluate(number, "dev", mutate)
    assert not session.results(number)
    assert session.attempts(number)[0].status == "failed"
    with pytest.raises(ValueError, match="digest changed"):
        session.freeze(number)


def test_retries_consume_the_same_budget_across_restarts(tmp_path: Path) -> None:
    session = Session.create(
        tmp_path,
        SessionInfo(
            task="test",
            metric="score",
            experiment="test",
            budget=Budget(max_attempts=2, max_wall_seconds=20, dev_trials=2),
        ),
    )
    number = session.submit("answer", b"42", "first")

    def fail(trial: Trial) -> Evaluation:
        assert trial.remaining_seconds == 20
        raise RuntimeError("lost device")

    with pytest.raises(RuntimeError, match="lost device"):
        session.evaluate(number, "dev", fail)
    session.confirm_recovery(
        number, session.attempts(number)[0].trial.directory, "simulation reset"
    )

    def done(trial: Trial) -> Evaluation:
        assert trial.remaining_seconds is not None and 0 < trial.remaining_seconds < 20
        return Evaluation(score=1)

    with pytest.raises(RuntimeError, match="Attempt budget"):
        Session(tmp_path).evaluate(number, "dev", done)
    assert session.usage().attempts == 2
    assert session.usage().recoveries == 1
    assert len(session.results(number)) == 1


def test_paired_comparison_pins_both_artifacts_before_any_reserve_trial(session: Session) -> None:
    baseline = session.submit("a", b"baseline", "control")
    selected = session.submit("b", b"repair", "reduce misses")

    def score(trial: Trial) -> Evaluation:
        return Evaluation(score=float(trial.artifact.read_bytes() == b"repair"))

    session.evaluate(baseline, "dev", score)
    with pytest.raises(RuntimeError, match="development"):
        session.freeze(selected, reference=baseline)
    session.evaluate(selected, "dev", score)
    session.freeze(selected, reference=baseline)
    session.evaluate(selected, "heldout", score)
    assert session.info().heldout_score is None
    resumed = Session(session.dir)
    with pytest.raises(RuntimeError, match="frozen comparison"):
        resumed.freeze(selected, reference=selected)
    resumed.evaluate(baseline, "heldout", score)
    assert resumed.info().heldout_score == 1
    assert resumed.info().reference_candidate == baseline
    assert resumed.info().status == "scored"
    assert len(resumed.results(baseline)) == 5


def test_training_accounted_separately_even_when_worker_fails(session):
    parent = session.submit("model", b"first", "initial")
    directory = session.dir / "training" / "a"
    run = TrainingRun(
        parent_sha256=digest(session.artifact(parent)),
        inputs={},
        argv=["fit"],
        checkpoint=directory / "checkpoint",
        started_at=0,
    )
    with pytest.raises(RuntimeError, match="GPU"):
        with session.training(directory, run):
            raise RuntimeError("GPU unavailable")
    assert session.training_runs()[0].error == "RuntimeError: GPU unavailable"
    second = session.dir / "training" / "b"
    job = run.model_copy(update={"checkpoint": second / "checkpoint", "error": None})
    with session.training(second, job):
        job.checkpoint.write_bytes(b"trained")
    assert session.training_runs()[1].checkpoint_sha256 == digest(job.checkpoint)
    usage = session.usage()
    assert usage.training_runs == 2
    assert usage.attempts == 0
    assert usage.training_seconds == usage.wall_seconds
    assert usage.unknown_wall == 0
    session.freeze(parent)
    with pytest.raises(RuntimeError, match="frozen"):
        with session.training(second, job):
            pytest.fail("Training after freeze")


def test_paired_export_binds_the_decision_to_both_artifacts(session, tmp_path):
    reference = session.submit("a", b"baseline", "control")
    selected = session.submit("b", b"child", "improve")
    for number in (reference, selected):
        session.evaluate(number, "dev", lambda _: Evaluation(score=1))
    session.freeze(selected, reference=reference)
    for number in (reference, selected):
        session.evaluate(number, "heldout", lambda _: Evaluation(score=1))
    root = tmp_path / "skills"
    comparison = {
        "reference": reference,
        "selected": selected,
        "decision": "accept",
        "candidate_sha256": {str(n): digest(session.artifact(n)) for n in (reference, selected)},
    }
    receipt = session.dir / "comparison.json"
    for wrong in ({"decision": "reject"}, {"candidate_sha256": {"1": "stale"}}):
        receipt.write_text(json.dumps({**comparison, **wrong}))
        with pytest.raises(ValueError, match="accepted comparison"):
            export_artifact(session, root, "Use the measured candidate")
    receipt.write_text(json.dumps(comparison))
    skill = export_artifact(session, root, "Use the measured candidate")
    assert json.loads((skill / "assets/validation.json").read_text())["comparison"] == comparison


def test_interrupted_receipt_after_score_resumes_only_unmeasured_trials(session, mocker):
    from dimos.autoresearch.storage import write_text

    def interrupt_receipt(path, text):
        if path.name == "attempt.json" and json.loads(text)["status"] == "completed":
            raise KeyboardInterrupt
        write_text(path, text)

    candidate = session.submit("policy", b"first", "baseline")
    patched = mocker.patch("dimos.autoresearch.session.write_text", side_effect=interrupt_receipt)
    with pytest.raises(KeyboardInterrupt):
        session.evaluate(candidate, "dev", lambda _: Evaluation(score=1))
    mocker.stop(patched)
    reopened = Session(session.dir)
    (attempt,) = reopened.attempts(candidate)
    assert attempt.status == "running"
    reopened.confirm_recovery(candidate, attempt.trial.directory, "Verified stop and reset")
    reopened.evaluate(candidate, "dev", lambda _: Evaluation(score=0))
    assert [(r.index, r.score) for r in reopened.results(candidate)] == [(0, 1), (1, 0)]
    assert [a.status for a in reopened.attempts(candidate)] == ["completed", "completed"]
    assert reopened.usage().recoveries == 1
