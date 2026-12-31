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

import signal
import subprocess
from unittest.mock import MagicMock

import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall
from dimos.evals.environments.hardware import HardwareEnvironment
from dimos.evals.environments.live import LiveEnvironment
from dimos.evals.scorers import human
from dimos.evals.types import OperatorAnswer


def environment(*, task="pick the cup", **kwargs):
    return HardwareEnvironment(blueprint=["xarm-grasp"], task=task, **kwargs)


@pytest.fixture
def launch(mocker):
    return mocker.patch.object(LiveEnvironment, "start")


@pytest.mark.parametrize("typed", [["n"], ["y", "yes", " N "]])
def test_n_skips_the_task_without_starting_the_robot(mocker, launch, typed):
    read = mocker.patch("builtins.input", side_effect=typed)

    with pytest.raises(RuntimeError, match="^operator did not confirm the robot is ready$"):
        environment(task="place the cup").start(())

    assert read.call_count == len(typed)
    assert all("place the cup" in call.args[0] for call in read.call_args_list)
    launch.assert_not_called()


@pytest.mark.parametrize(
    "typed",
    [
        ["start"],
        [" StArT "],
        ["y", "start"],
        ["yes", "yes please", "y n", "not ready", "not yes", "start"],
        ["", "a", "h", "u", "star", "restart", "start!", "start"],
    ],
)
def test_start_launches_the_robot_once(mocker, launch, typed):
    read = mocker.patch("builtins.input", side_effect=typed)

    assert environment().start(("arm",), requires_mcp=True) is launch.return_value
    launch.assert_called_once_with(("arm",), requires_mcp=True)
    assert read.call_count == len(typed)
    for call in read.call_args_list:
        prompt = call.args[0]
        assert "pick the cup" in prompt
        assert "Is the scene reset and the robot ready, with the area clear?" in prompt
        assert prompt.endswith("Type start to begin, or n to skip: ")


def test_stop_halts_the_robot_before_releasing_it(mocker):
    calls = []
    app = MagicMock()
    app.skills.cancel.side_effect = lambda: calls.append(("halt", "cancel"))
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    mocker.patch.object(LiveEnvironment, "stop", side_effect=lambda: calls.append(("release",)))
    env = environment(stop_tool="cancel")
    env._recording = MagicMock()

    env.stop()

    assert calls == [("halt", "cancel"), ("release",)]
    app.stop.assert_called_once()


def test_stop_halts_a_stack_without_skills_through_its_rpc(mocker):
    app = MagicMock()
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    mocker.patch.object(LiveEnvironment, "stop")
    env = environment(stop_rpc="LeRobotPolicyModule.stop_rollout")
    env._recording = MagicMock()

    env.stop()

    app.get_module.assert_called_once_with("LeRobotPolicyModule")
    app.get_module.return_value.stop_rollout.assert_called_once()
    app.stop.assert_called_once()


@pytest.mark.parametrize(
    "status",
    [
        {"active": True},
        {"active": False, "last_error": "Failed to cancel policy trajectory"},
        {"active": False, "last_error": "NaN; cancel failed", "stop_error": "cancel failed"},
    ],
)
def test_a_halt_the_policy_does_not_confirm_warns_the_operator(mocker, status):
    app = MagicMock()
    app.get_module.return_value.stop_rollout.return_value = status
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    mocker.patch.object(LiveEnvironment, "stop")
    error = mocker.patch("dimos.evals.environments.hardware.logger.error")
    env = environment(stop_rpc="LeRobotPolicyModule.stop_rollout")
    env._recording = MagicMock()

    env.stop()

    assert "HALT FAILED" in error.call_args.args[0]


def test_a_failed_halt_warns_the_operator_and_still_stops_dimos(mocker):
    app = MagicMock()
    app.skills.cancel.side_effect = RuntimeError("Stop was not confirmed by the coordinator")
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    release = mocker.patch.object(LiveEnvironment, "stop")
    error = mocker.patch("dimos.evals.environments.hardware.logger.error")
    env = environment(stop_tool="cancel")
    env._recording = MagicMock()

    env.stop()

    assert "HALT FAILED" in error.call_args.args[0]
    release.assert_called_once()


def test_a_policy_that_failed_but_stopped_is_a_confirmed_halt(mocker):
    app = MagicMock()
    app.get_module.return_value.stop_rollout.return_value = {
        "active": False,
        "last_error": "policy returned NaN",
        "stop_error": None,
    }
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    mocker.patch.object(LiveEnvironment, "stop")
    error = mocker.patch("dimos.evals.environments.hardware.logger.error")
    env = environment(stop_rpc="LeRobotPolicyModule.stop_rollout")
    env._recording = MagicMock()

    env.stop()

    error.assert_not_called()


def test_a_failed_skill_halt_does_not_skip_the_rpc_halt(mocker):
    app = MagicMock()
    app.skills.cancel.side_effect = RuntimeError("Stop was not confirmed by the coordinator")
    app.get_module.return_value.stop_rollout.return_value = {"active": False, "last_error": None}
    mocker.patch("dimos.porcelain.dimos.Dimos.connect", return_value=app)
    mocker.patch.object(LiveEnvironment, "stop")
    error = mocker.patch("dimos.evals.environments.hardware.logger.error")
    env = environment(stop_tool="cancel", stop_rpc="LeRobotPolicyModule.stop_rollout")
    env._recording = MagicMock()

    env.stop()

    app.get_module.return_value.stop_rollout.assert_called_once()
    assert "HALT FAILED" in error.call_args.args[0]


def test_a_case_that_never_started_is_not_halted(mocker):
    connect = mocker.patch("dimos.porcelain.dimos.Dimos.connect")
    mocker.patch.object(LiveEnvironment, "stop")
    environment(stop_tool="cancel").stop()
    connect.assert_not_called()


def test_the_real_robot_is_launched_without_simulation():
    proc = DimosCliCall()

    environment(module_env={"A__B": "1"}).configure_launch(proc)

    assert proc.simulator is None
    assert proc.extra_env["A__B"] == "1"


def test_hardware_needs_an_operator_terminal(mocker):
    mocker.patch("sys.stdin.isatty", return_value=False)
    with pytest.raises(RuntimeError, match="interactive terminal"):
        environment().preflight(MagicMock())


@pytest.mark.parametrize("stops_in_time", [True, False])
def test_dimos_is_stopped_like_dimos_stop_then_killed_if_it_hangs(mocker, stops_in_time):
    killpg = mocker.patch("dimos.evals.environments.live.os.killpg")
    proc = MagicMock()
    process = proc.process
    process.poll.return_value = None
    if not stops_in_time:
        process.wait.side_effect = [subprocess.TimeoutExpired("dimos", 30.0), 0]

    environment()._stop_process(proc)

    process.send_signal.assert_called_once_with(signal.SIGTERM)
    if stops_in_time:
        killpg.assert_not_called()
    else:
        killpg.assert_called_once_with(process.pid, signal.SIGKILL)
    assert proc.process is None  # reaped; DimosCliCall.stop has no group left to signal
    proc.stop.assert_called_once()


@pytest.mark.parametrize(
    ("typed", "answer"),
    [
        (["a"], OperatorAnswer.WITHOUT_HELP),
        ([" H "], OperatorAnswer.WITH_HELP),
        (["", "y", "n"], OperatorAnswer.NO),  # it asks until it gets one of the four
        (["u"], OperatorAnswer.UNKNOWN),
    ],
)
def test_human_grade_is_what_the_operator_saw(mocker, typed, answer):
    read = mocker.patch("builtins.input", side_effect=typed)
    outcome = MagicMock()
    outcome.trajectory.final_answer = "Holding the cup."

    assert human("pick the cup")(outcome) == answer
    assert read.call_count == len(typed)
    assert all("pick the cup" in call.args[0] for call in read.call_args_list)
