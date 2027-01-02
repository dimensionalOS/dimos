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

"""Roll out a pinned trial through the selected provider in a composite blueprint."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import pytest
from pytest_mock import MockerFixture

from dimos.autoresearch.session import Trial
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.evals.agents.rollout import RolloutSubject
from dimos.evals.environments.modules.simulation_rollout import SimulationRollout
from dimos.evals.environments.rollout import RolloutEnvironment, TrialEnvironment
from dimos.evals.runner import EvalRunner
from dimos.evals.types import EvalCase
from dimos.porcelain.dimos import Dimos
from dimos.protocols.rollout import RolloutControlSpec


class WriteResult(SimulationRollout):
    def prepare(self) -> None:
        self.value = self.config.candidate.read_text()

    def execute(self) -> None:
        (self.config.output / "result").write_text(self.value)


@pytest.fixture
def provider(tmp_path: Path) -> Iterator[WriteResult]:
    artifact = tmp_path / "answer"
    artifact.write_text("42")
    module = WriteResult(task="write", candidate=artifact, output=tmp_path)
    try:
        yield module
    finally:
        module.stop()


def test_changed_candidate_cannot_start(provider: WriteResult) -> None:
    provider.preflight_rollout()
    provider.config.candidate.write_text("43")
    with pytest.raises(RuntimeError, match="Candidate changed"):
        provider.start_rollout()
    assert not (provider.config.output / "result").exists()


def test_failed_episode_does_not_refuse_the_next_task(provider: WriteResult) -> None:
    result = provider.config.output / "result"
    result.mkdir()  # The first episode cannot write its result.
    provider.preflight_rollout()
    provider.start_rollout()
    failed = provider.stop_rollout()
    assert "IsADirectoryError" in (failed["rollout_error"] or "")

    result.rmdir()
    accepted = provider.set_task("write")
    assert accepted["last_error"] is None
    assert accepted["rollout_error"] == failed["rollout_error"]
    provider.preflight_rollout()
    provider.start_rollout()
    stopped = provider.stop_rollout()
    assert stopped["rollout_error"] is None
    assert result.read_text() == "42"


def test_trial_selects_named_provider_and_preserves_workers(
    provider: WriteResult, mocker: MockerFixture, tmp_path: Path
) -> None:
    trial = Trial(
        task="fixture", split="dev", index=0, directory=tmp_path, artifact=provider.config.candidate
    )
    blueprint = autoconnect(
        WriteResult.blueprint(
            instance_name="left", task="write", candidate=trial.artifact, output=tmp_path / "other"
        ),
        WriteResult.blueprint(
            instance_name="right", task="write", candidate=trial.artifact, output=trial.directory
        ),
    ).global_config(n_workers=2)
    build = mocker.patch.object(ModuleCoordinator, "build")
    app = mocker.patch.object(Dimos, "connect").return_value
    app.find_module_by_spec.return_value = provider

    def configure(submitted: Trial) -> RolloutEnvironment:
        return RolloutEnvironment(
            blueprint, {"result": submitted.directory / "result"}, instance_name="right"
        )

    case = EvalCase(
        id="write",
        inputs="write",
        environment=TrialEnvironment(configure),
        grade=lambda outcome: float(outcome.artifacts["result"].read_text() == "42"),
    )
    subject = RolloutSubject(trial=trial, poll_s=0.01)
    (result,) = EvalRunner(out_dir=tmp_path, strict=True).run([case], subject)
    assert result.passed
    assert result.model_turns == 0
    assert result.final_answer == ""
    build.assert_called_once_with(blueprint)
    app.find_module_by_spec.assert_called_once_with(RolloutControlSpec, instance_name="right")
    app.stop.assert_called_once_with()
    build.return_value.stop.assert_called_once_with()


def test_stop_waits_for_simulation_to_acknowledge_cancellation(
    provider: WriteResult, mocker: MockerFixture
) -> None:
    def wait_for_stop() -> None:
        if not provider.cancelled.wait(timeout=5):
            raise TimeoutError("Cancellation not delivered")
        (provider.config.output / "halted").touch()

    mocker.patch.object(provider, "execute", side_effect=wait_for_stop)
    provider.preflight_rollout()
    provider.start_rollout()
    with pytest.raises(RuntimeError, match="during execution"):
        provider.set_task("write")
    halted = provider.stop_rollout()
    assert not halted["active"]
    assert halted["rollout_error"] is None
    assert (provider.config.output / "halted").is_file()
