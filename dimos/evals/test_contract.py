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
import importlib
from pathlib import Path
import subprocess
from typing import Any, Protocol

import pytest
from pytest_mock import MockerFixture

from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.policy import PolicySubject
from dimos.evals.contract import (
    ContractError,
    EnvironmentContract,
    Host,
    Requirements,
    SubjectContract,
    check,
    mismatches,
    unmet,
)
from dimos.evals.embodiments import XARM7
from dimos.evals.environments.base import Environment
from dimos.evals.runner import EvalRunner, summarize
from dimos.evals.suites import xarm_policy
from dimos.evals.suites.dimsim_apartment_qa import SUITE as QUESTION_SUITE
from dimos.evals.types import EvalCase, RunningEnvironment, Trajectory
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.spec.utils import Spec

SIM = "xarm-sim-policy"
XARM7_SIM = EnvironmentContract(blueprint=(SIM,), embodiment=XARM7)
BARE_HOST = Host(simulators=frozenset(), gpu_vram_gb=0.0, gpu_rtx=False)


def _policy(**config: Any) -> SubjectContract:
    config.setdefault("joint_names", XARM7.joint_names)
    return PolicySubject(policy_path="ckpt", **config).contract()


class Gripper(Spec, Protocol):
    def squeeze_harder(self) -> None: ...


class Picky(Module):
    """Needs things the xArm stack does not have, to exercise each derived check."""

    color_image: In[JointState]
    thermal_image: In[Image]
    odom: In[Image]
    coordinator_joint_state: In[JointState]
    grasped: Out[JointState]
    _gripper: Gripper


def test_a_policy_fits_the_stack_it_was_configured_for() -> None:
    assert mismatches(XARM7_SIM, _policy()) == ()
    check(XARM7_SIM, _policy())


def test_what_the_policy_needs_is_read_from_its_module() -> None:
    declared = _policy()

    assert (declared.module.__name__, declared.inputs) == (
        "LeRobotPolicyModule",
        ("color_image", "coordinator_joint_state"),
    )


def test_each_need_the_stack_does_not_meet_is_named() -> None:
    picky = SubjectContract(module=Picky, inputs=("color_image", "thermal_image"))

    assert mismatches(XARM7_SIM, picky) == (
        f"needs color_image (JointState), {SIM} publishes Image",
        f"needs thermal_image (Image), no module in {SIM} publishes it",
        f"needs a module implementing Gripper, {SIM} has none",
    )


def test_an_input_the_subject_does_not_require_may_stay_unconnected() -> None:
    relaxed = SubjectContract(module=Picky, inputs=("coordinator_joint_state",))

    assert mismatches(XARM7_SIM, relaxed) == (
        f"needs a module implementing Gripper, {SIM} has none",
    )


def test_a_policy_on_a_question_suite_is_refused_for_what_its_stack_lacks() -> None:
    question = QUESTION_SUITE[0].environment.contract()

    found = mismatches(question, _policy())

    assert any("needs a module implementing PolicyControlSpec" in reason for reason in found)


def test_a_policy_needs_a_stack_at_all() -> None:
    assert mismatches(EnvironmentContract(), _policy()) == (
        "LeRobotPolicyModule needs a running robot stack, the environment launches none",
    )


def test_a_blueprint_that_cannot_be_read_is_left_to_the_launch() -> None:
    assert mismatches(EnvironmentContract(blueprint=("no-such-blueprint",)), _policy()) == ()


def test_a_policy_configured_for_another_image_size_is_refused() -> None:
    assert mismatches(XARM7_SIM, _policy(image_width=848)) == (
        "needs color_image of shape (480, 848), environment provides (480, 640)",
    )


def test_a_joint_the_robot_does_not_have_is_named() -> None:
    names = (*XARM7.joint_names[:-1], "arm/grippper")

    assert mismatches(XARM7_SIM, _policy(joint_names=names)) == (
        "needs joints arm/grippper, xarm7 has no such joints",
    )


def test_joint_order_is_not_checked() -> None:
    assert mismatches(XARM7_SIM, _policy(joint_names=XARM7.joint_names[::-1])) == ()


def test_the_real_camera_size_follows_its_environment_setting(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setenv("REALSENSECAMERA__WIDTH", "848")
    suite = importlib.reload(xarm_policy).SUITE
    hardware = next(case for case in suite if "hardware" in case.tags)

    assert mismatches(hardware.environment.contract(), _policy(image_width=848)) == ()
    assert mismatches(hardware.environment.contract(), _policy()) == (
        "needs color_image of shape (480, 640), environment provides (480, 848)",
    )
    monkeypatch.undo()
    importlib.reload(xarm_policy)


def test_the_xarm_policy_suite_fits_its_own_subject() -> None:
    for case in xarm_policy.SUITE:
        assert mismatches(case.environment.contract(), _policy()) == ()


@pytest.mark.parametrize(
    ("requirements", "missing"),
    [
        (Requirements(), ()),
        (Requirements(simulator="isaacsim"), ("needs the isaacsim simulator",)),
        (Requirements(gpu_rtx=True), ("needs an RTX GPU",)),
        (
            Requirements(gpu_vram_gb=24),
            ("needs a GPU with 24 GB, this machine has 0 GB",),
        ),
    ],
)
def test_unmet_names_what_a_bare_machine_lacks(
    requirements: Requirements, missing: tuple[str, ...]
) -> None:
    assert unmet(requirements, BARE_HOST) == missing


def test_a_machine_that_has_everything_meets_the_requirements() -> None:
    host = Host(simulators=frozenset({"isaacsim"}), gpu_vram_gb=96.0, gpu_rtx=True)

    assert unmet(Requirements(simulator="isaacsim", gpu_rtx=True, gpu_vram_gb=24), host) == ()


def test_probe_reads_the_largest_gpu_and_the_installed_simulators(mocker: MockerFixture) -> None:
    mocker.patch("dimos.evals.contract.shutil.which", return_value="/usr/bin/nvidia-smi")
    mocker.patch(
        "dimos.evals.contract.subprocess.run",
        return_value=subprocess.CompletedProcess(
            [], 0, stdout="NVIDIA GeForce GTX 1080, 8192\nNVIDIA RTX PRO 6000, 98304\n"
        ),
    )
    mocker.patch(
        "dimos.evals.contract.find_spec",
        side_effect=lambda package: object() if package == "mujoco" else None,
    )

    assert Host.probe() == Host(simulators=frozenset({"mujoco"}), gpu_vram_gb=96.0, gpu_rtx=True)


@pytest.mark.parametrize("failure", ["missing", "fails"])
def test_probe_reports_no_gpu_when_nvidia_smi_is_unusable(
    mocker: MockerFixture, failure: str
) -> None:
    mocker.patch(
        "dimos.evals.contract.shutil.which",
        return_value=None if failure == "missing" else "/usr/bin/nvidia-smi",
    )
    mocker.patch(
        "dimos.evals.contract.subprocess.run",
        side_effect=subprocess.CalledProcessError(9, "nvidia-smi"),
    )
    mocker.patch("dimos.evals.contract.find_spec", return_value=None)

    assert Host.probe() == BARE_HOST


class DeclaredEnvironment(Environment):
    def __init__(self, declared: EnvironmentContract | None) -> None:
        super().__init__(contract=declared)
        self.started = False

    def start(self, modules: Sequence[str], *, requires_mcp: bool = False) -> RunningEnvironment:
        self.started = True
        raise RuntimeError("stop here: the test only needs to know the case was started")


class DeclaredSubject(EvalSubject):
    def __init__(self, declared: SubjectContract | None) -> None:
        super().__init__()
        self.declared = declared

    def contract(self) -> SubjectContract | None:
        return self.declared

    def run(
        self, inputs: str, env: RunningEnvironment, run_dir: Path, *, timeout_s: float
    ) -> Trajectory:
        raise AssertionError("the environment never starts")


def _run(
    tmp_path: Path,
    mocker: MockerFixture,
    environment: EnvironmentContract | None,
    subject: SubjectContract | None,
    *,
    strict: bool = False,
) -> tuple[Any, DeclaredEnvironment]:
    mocker.patch("dimos.evals.runner.Host.probe", return_value=BARE_HOST)
    declared = DeclaredEnvironment(environment)
    case = EvalCase(id="case", inputs="do it", environment=declared, grade=lambda outcome: 1.0)
    [result] = EvalRunner(out_dir=tmp_path, strict=strict).run([case], DeclaredSubject(subject))
    return result, declared


def test_the_runner_refuses_a_mismatch_before_the_environment_starts(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    result, environment = _run(tmp_path, mocker, XARM7_SIM, _policy(image_width=848))

    assert result.error == (
        "preflight: DeclaredSubject cannot run on case:\n"
        "  - needs color_image of shape (480, 848), environment provides (480, 640)"
    )
    assert not result.skipped
    assert not environment.started


def test_an_environment_that_declares_nothing_refuses_a_policy(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    result, environment = _run(tmp_path, mocker, None, _policy())

    assert "needs a running robot stack" in result.error
    assert not environment.started


def test_a_strict_run_raises_the_contract_error(tmp_path: Path, mocker: MockerFixture) -> None:
    with pytest.raises(ContractError):
        _run(tmp_path, mocker, None, _policy(), strict=True)


def test_the_runner_skips_a_case_this_machine_cannot_run(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    needs_isaac = EnvironmentContract(requires=Requirements(simulator="isaacsim"))

    result, environment = _run(tmp_path, mocker, needs_isaac, None)

    assert (result.skipped, result.error) == ("needs the isaacsim simulator", "")
    assert not environment.started
    summary = summarize([result])
    assert (summary.n, summary.skipped, summary.errors) == (1, 1, 0)


@pytest.mark.parametrize(
    ("environment", "subject"), [(XARM7_SIM, None), (None, None), (XARM7_SIM, _policy())]
)
def test_the_runner_starts_cases_that_fit_or_declare_nothing(
    tmp_path: Path,
    mocker: MockerFixture,
    environment: EnvironmentContract | None,
    subject: SubjectContract | None,
) -> None:
    result, started = _run(tmp_path, mocker, environment, subject)

    assert started.started
    assert not result.skipped
    assert "cannot run on" not in result.error
