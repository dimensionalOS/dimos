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
from pathlib import Path
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.policy import POLICY_MODULE
from dimos.evals.environments.base import Environment
from dimos.evals.environments.hardware import HardwareEnvironment
from dimos.evals.preflight import check_wiring, compose, unmet
from dimos.evals.runner import EvalRunner, summarize
from dimos.evals.suites.dimsim_apartment_qa import SUITE as QUESTION_SUITE
from dimos.evals.suites.xarm_policy import SUITE as XARM_POLICY_SUITE
from dimos.evals.types import EvalCase, RunningEnvironment, Trajectory

SIM = ("xarm-sim-policy",)
GO2 = ("unitree-go2",)
POLICY = (POLICY_MODULE,)


def _composed(environment: Sequence[str], subject: Sequence[str]) -> Any:
    blueprint = compose(environment, subject)
    assert blueprint is not None
    return blueprint


def test_a_policy_wires_into_every_stack_of_its_own_suite() -> None:
    for case in XARM_POLICY_SUITE:
        check_wiring(_composed(case.environment.blueprints(), POLICY))


def test_a_policy_on_a_question_suite_is_refused_for_the_module_its_stack_lacks() -> None:
    stack = QUESTION_SUITE[0].environment.blueprints()

    with pytest.raises(Exception, match="PolicyControlSpec"):
        check_wiring(_composed(stack, POLICY))


def test_an_environment_attached_to_a_running_dimos_launches_no_stack() -> None:
    launched = HardwareEnvironment(blueprint=["xarm-policy"], task="pick")
    attached = HardwareEnvironment(blueprint=["xarm-policy"], task="pick", attach=True)

    assert (launched.blueprints(), attached.blueprints()) == (("xarm-policy",), ())


def test_an_environment_without_a_stack_composes_nothing() -> None:
    assert compose((), POLICY) is None


def test_unmet_is_the_blueprints_own_failed_requirements() -> None:
    blueprint = _composed(SIM, ()).requirements(lambda: None, lambda: "needs an RTX GPU")

    assert unmet(blueprint) == ("needs an RTX GPU",)
    assert unmet(_composed(SIM, ())) == ()


def test_unmet_includes_a_module_dependency_that_is_not_installed(mocker: MockerFixture) -> None:
    mocker.patch(
        "dimos.core.coordination.module_coordinator.check_module_dependencies",
        side_effect=ImportError("install the mujoco extra"),
    )

    assert unmet(_composed(SIM, ())) == ("install the mujoco extra",)


class StubEnvironment(Environment):
    def __init__(self, stack: tuple[str, ...]) -> None:
        super().__init__()
        self.stack = stack
        self.started = False

    def blueprints(self) -> tuple[str, ...]:
        return self.stack

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        self.started = True
        raise RuntimeError("stop here: the test only needs to know the case was started")


class StubSubject(EvalSubject):
    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        raise AssertionError("the environment never starts")


def _run(
    tmp_path: Path, stack: tuple[str, ...], modules: tuple[str, ...], *, strict: bool = False
) -> tuple[Any, StubEnvironment]:
    environment = StubEnvironment(stack)
    case = EvalCase(id="case", inputs="do it", environment=environment, grade=lambda outcome: 1.0)
    [result] = EvalRunner(out_dir=tmp_path, strict=strict).run([case], StubSubject(modules=modules))
    return result, environment


def test_the_runner_refuses_a_stack_that_cannot_wire_before_it_starts(tmp_path: Path) -> None:
    result, environment = _run(tmp_path, GO2, POLICY)

    assert result.error.startswith("preflight: LeRobotPolicyModule has a module reference")
    assert "PolicyControlSpec" in result.error
    assert not result.skipped
    assert not environment.started


def test_a_strict_run_raises_what_the_coordinator_would(tmp_path: Path) -> None:
    with pytest.raises(Exception, match="PolicyControlSpec"):
        _run(tmp_path, GO2, POLICY, strict=True)


def test_the_runner_skips_a_case_this_machine_cannot_run(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    needs_isaac = _composed(SIM, POLICY).requirements(lambda: "needs the isaacsim simulator")
    mocker.patch("dimos.evals.runner.compose", return_value=needs_isaac)

    result, environment = _run(tmp_path, SIM, POLICY)

    assert (result.skipped, result.error) == ("needs the isaacsim simulator", "")
    assert not environment.started
    summary = summarize([result])
    assert (summary.n, summary.skipped, summary.errors) == (1, 1, 0)


@pytest.mark.parametrize(
    ("stack", "modules"),
    [(SIM, POLICY), (SIM, ()), ((), ()), (("no-such-blueprint",), POLICY)],
    ids=["fits", "no subject modules", "no stack", "cannot be composed here"],
)
def test_the_runner_starts_everything_else(
    tmp_path: Path, stack: tuple[str, ...], modules: tuple[str, ...]
) -> None:
    result, started = _run(tmp_path, stack, modules)

    assert started.started
    assert not result.skipped
    assert "preflight" not in result.error
