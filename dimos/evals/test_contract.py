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
from typing import Any

import pytest
from pytest_mock import MockerFixture

from dimos.evals.agents.base import EvalSubject
from dimos.evals.agents.policy import PolicySubject
from dimos.evals.contract import (
    INSTRUCTION,
    JOINT_STATE,
    TEXT_ENVIRONMENT,
    TEXT_SUBJECT,
    ActionSpace,
    Channel,
    ContractError,
    EnvironmentContract,
    Host,
    Requirements,
    SubjectContract,
    check,
    mismatches,
    unmet,
)
from dimos.evals.embodiments import WRIST_CAMERA, XARM7
from dimos.evals.environments.base import Environment
from dimos.evals.runner import EvalRunner, summarize
from dimos.evals.suites import xarm_policy
from dimos.evals.suites.xarm_policy import SUITE as XARM_POLICY_SUITE
from dimos.evals.types import EvalCase, RunningEnvironment, Trajectory
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState

XARM7_SIM = EnvironmentContract(
    embodiment=XARM7, provides=XARM7.channels(), accepts=(ActionSpace.JOINT_POSITION,)
)
BARE_HOST = Host(simulators=frozenset(), gpu_vram_gb=0.0, gpu_rtx=False)


def _policy(**config: Any) -> SubjectContract:
    config.setdefault("joint_names", XARM7.joint_names)
    return PolicySubject(policy_path="ckpt", **config).contract()


def _needs(channel: Channel) -> SubjectContract:
    return SubjectContract(consumes=(channel,), emits=ActionSpace.JOINT_POSITION)


def test_a_policy_fits_the_robot_it_was_configured_for() -> None:
    assert mismatches(XARM7_SIM, _policy()) == ()
    check(XARM7_SIM, _policy())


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
        "needs camera/wrist of shape (480, 640), environment provides (480, 848)",
    )
    monkeypatch.undo()
    importlib.reload(xarm_policy)


def test_a_policy_on_a_question_suite_lists_everything_it_lacks() -> None:
    with pytest.raises(ContractError) as raised:
        check(TEXT_ENVIRONMENT, _policy(), environment_name="apartment_qa", subject_name="ACT")

    assert raised.value.mismatches == (
        "needs joint_state (JointState), environment does not provide it",
        "needs camera/wrist (Image), environment does not provide it",
        "emits joint_position, environment accepts text, tool_calls",
    )
    assert str(raised.value).startswith("ACT cannot run on apartment_qa:\n  - needs joint_state")


def test_a_question_answerer_cannot_drive_a_robot() -> None:
    assert mismatches(XARM7_SIM, TEXT_SUBJECT) == (
        "emits text, environment accepts joint_position",
    )


def test_a_question_answerer_fits_a_question_suite() -> None:
    assert mismatches(TEXT_ENVIRONMENT, TEXT_SUBJECT) == ()


@pytest.mark.parametrize(
    ("needed", "mismatch"),
    [
        (
            Channel(name=JOINT_STATE, msg_type=JointState, shape=(7,)),
            "needs joint_state of shape (7,), environment provides (8,)",
        ),
        (
            Channel(name=WRIST_CAMERA, msg_type=Image, shape=(480, 848)),
            "needs camera/wrist of shape (480, 848), environment provides (480, 640)",
        ),
        (
            Channel(name=WRIST_CAMERA, msg_type=JointState),
            "needs camera/wrist (JointState), environment provides Image",
        ),
        (
            Channel(name="camera/exterior_left", msg_type=Image),
            "needs camera/exterior_left (Image), environment does not provide it",
        ),
    ],
)
def test_a_channel_that_does_not_match_is_named(needed: Channel, mismatch: str) -> None:
    assert mismatches(XARM7_SIM, _needs(needed)) == (mismatch,)


def test_a_channel_without_a_shape_accepts_any_size() -> None:
    assert mismatches(XARM7_SIM, _needs(Channel(name=WRIST_CAMERA, msg_type=Image))) == ()


def test_a_policy_configured_for_another_image_size_is_refused() -> None:
    assert mismatches(XARM7_SIM, _policy(image_width=848)) == (
        "needs camera/wrist of shape (480, 848), environment provides (480, 640)",
    )


@pytest.mark.parametrize(
    ("environment", "mismatch"),
    [
        (XARM7_SIM, "trained for droid, environment is xarm7"),
        (
            EnvironmentContract(provides=(), accepts=(ActionSpace.JOINT_POSITION,)),
            "trained for droid, environment is not a robot",
        ),
    ],
)
def test_a_subject_trained_for_another_robot_is_refused(
    environment: EnvironmentContract, mismatch: str
) -> None:
    subject = SubjectContract(consumes=(), emits=ActionSpace.JOINT_POSITION, embodiments=("droid",))

    assert mismatches(environment, subject) == (mismatch,)


def test_an_embodiment_provides_its_instruction_joints_and_cameras() -> None:
    assert XARM7.channels() == (
        Channel(name=INSTRUCTION, msg_type=str),
        Channel(name=JOINT_STATE, msg_type=JointState, shape=(8,)),
        Channel(name=WRIST_CAMERA, msg_type=Image, shape=(480, 640)),
    )


def test_the_xarm_policy_suite_fits_its_own_subject() -> None:
    for case in XARM_POLICY_SUITE:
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
    result, environment = _run(tmp_path, mocker, XARM7_SIM, TEXT_SUBJECT)

    assert result.error == (
        "preflight: DeclaredSubject cannot run on case:\n"
        "  - emits text, environment accepts joint_position"
    )
    assert not result.skipped
    assert not environment.started


def test_an_environment_that_declares_nothing_refuses_a_policy(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    result, environment = _run(tmp_path, mocker, None, _policy())

    assert "emits joint_position, environment accepts text, tool_calls" in result.error
    assert not environment.started


def test_a_strict_run_raises_the_contract_error(tmp_path: Path, mocker: MockerFixture) -> None:
    with pytest.raises(ContractError):
        _run(tmp_path, mocker, XARM7_SIM, TEXT_SUBJECT, strict=True)


def test_the_runner_skips_a_case_this_machine_cannot_run(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    needs_isaac = EnvironmentContract(
        provides=(), accepts=(ActionSpace.TEXT,), requires=Requirements(simulator="isaacsim")
    )

    result, environment = _run(tmp_path, mocker, needs_isaac, TEXT_SUBJECT)

    assert (result.skipped, result.error) == ("needs the isaacsim simulator", "")
    assert not environment.started
    summary = summarize([result])
    assert (summary.n, summary.skipped, summary.errors) == (1, 1, 0)


@pytest.mark.parametrize(
    ("environment", "subject"),
    [(None, TEXT_SUBJECT), (XARM7_SIM, None), (None, None), (TEXT_ENVIRONMENT, TEXT_SUBJECT)],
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
