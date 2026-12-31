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

import os
import pty
from queue import Queue
import select
import signal
import subprocess
import sys
from threading import Event, Thread
import time
from unittest.mock import MagicMock

import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall
from dimos.evals.environments.hardware import HardwareEnvironment
from dimos.evals.environments.live import LiveEnvironment
from dimos.evals.scorers import human
from dimos.evals.types import OperatorAnswer
from dimos.utils import prompt


def environment(**kwargs):
    return HardwareEnvironment(blueprint=["xarm-grasp"], task="pick the cup", **kwargs)


@pytest.fixture
def launch(mocker):
    return mocker.patch.object(LiveEnvironment, "start")


@pytest.mark.parametrize("reply", ["n", "y n", "y", "yes please", ""])
def test_robot_does_not_start_until_the_operator_confirms(mocker, launch, reply):
    ask = mocker.patch("dimos.evals.environments.hardware.ask", return_value=reply)

    with pytest.raises(RuntimeError, match="did not confirm"):
        environment().start(())

    assert "pick the cup" in ask.call_args.args[0]
    launch.assert_not_called()


@pytest.fixture
def terminal(monkeypatch):
    """Delay delivery of the buffered question until the PTY echoes the early keys."""
    keyboard, slave = pty.openpty()
    with (
        os.fdopen(keyboard, "r+b", 0) as operator,
        os.fdopen(slave) as stdin,
        os.fdopen(os.dup(slave), "w", buffering=4096) as stdout,
    ):
        os.set_blocking(keyboard, False)
        os.set_blocking(slave, False)
        write = stdout.buffer.raw.write
        readline = stdin.readline

        def respond(prompt, *, before=b"", during=b"", reply=b"n\n"):
            deadline = time.monotonic() + 2
            visible = b""

            def wait_for(stream):
                remaining = deadline - time.monotonic()
                assert remaining > 0 and select.select([stream], [], [], remaining)[0], (
                    f"Timed out waiting for {stream} during {prompt!r}"
                )

            def expect(text):
                seen = b""
                while text not in seen:
                    wait_for(operator)
                    chunk = operator.read(4096)
                    assert chunk
                    seen += chunk.replace(b"\r", b"")

            def type_keys(keys):
                if keys:
                    assert operator.write(keys) == len(keys)
                    expect(keys)  # Even an incomplete line must have reached the terminal.
                    if keys.endswith(b"\n"):
                        wait_for(stdin)

            def deliver_question(data):
                nonlocal visible
                type_keys(during)
                size = write(data)
                assert size == len(data)
                expect(bytes(data))
                visible += bytes(data)
                return size

            def read_reply():
                assert prompt in visible
                type_keys(reply)
                return readline()

            monkeypatch.setattr("sys.stdin", stdin)
            monkeypatch.setattr("sys.stdout", stdout)
            monkeypatch.setattr(stdout.buffer.raw, "write", deliver_question)
            monkeypatch.setattr(stdin, "readline", read_reply)
            type_keys(before)

        yield respond


@pytest.mark.parametrize(
    ("before", "during", "reply"),
    [
        (b"y\n", b"", b"n\n"),
        (b"yes\n", b"", b"n\n"),
        (b"", b"yes\n", b"n\n"),
        (b"ye", b"s\n", b"n\n"),
        (b"not read", b"y\n", b"n\n"),
        (b"not ", b"", b"yes\n"),
        (b"", b"ye", b"s\n"),
    ],
)
def test_a_key_typed_before_the_question_does_not_answer_it(
    terminal, launch, before, during, reply
):
    terminal(b"area clear?", before=before, during=during, reply=reply)

    with pytest.raises(RuntimeError, match="did not confirm"):
        environment().start(())
    launch.assert_not_called()


def test_a_suffix_buffered_by_stdin_cannot_start_the_robot(terminal, launch):
    terminal(b"area clear?", before=b"not yes\n")
    assert sys.stdin.read(4) == "not "  # Leave the rest of this line in Python's buffer.

    with pytest.raises(RuntimeError, match="did not confirm"):
        environment().start(())
    launch.assert_not_called()


def test_concurrent_readiness_prompts_keep_replies_with_their_tasks(mocker, launch):
    timeout = 2
    reading, second_progress, release = Event(), Event(), Event()
    replies, outcomes = Queue(), Queue()
    replies.put("n")
    replies.put("yes")

    def read_reply():
        if not reading.is_set():
            reading.set()
            assert release.wait(timeout)
            return replies.get_nowait()
        reply = replies.get_nowait()
        second_progress.set()
        return reply

    def start(robot, name):
        try:
            result = robot.start((name,))
        except RuntimeError as exc:
            result = str(exc)
        outcomes.put((name, result))

    mocker.patch("sys.stdin.isatty", return_value=True)
    show = mocker.patch.object(prompt, "print", create=True)
    drain = mocker.patch.object(prompt, "_discard_typeahead", return_value=False)
    read = mocker.patch.object(prompt, "input", create=True, side_effect=read_reply)

    # Observe contention on the real lock. Without it, the second read signals progress.
    lock = getattr(prompt, "_ask_lock", None)

    def enter():
        if not lock.acquire(blocking=False):
            second_progress.set()
            assert lock.acquire(timeout=timeout)

    go2 = HardwareEnvironment(blueprint=["unitree-go2"], task="walk forward")
    first = Thread(target=start, args=(environment(), "arm"), daemon=True)
    second = Thread(target=start, args=(go2, "go2"), daemon=True)
    first.start()
    try:
        assert reading.wait(timeout)
        observed = mocker.patch.object(prompt, "_ask_lock", create=True)
        observed.__enter__.side_effect = enter
        observed.__exit__.side_effect = lambda *_: lock.release()
        second.start()
        assert second_progress.wait(timeout)
        before_release = (show.call_count, drain.call_count, read.call_count)
    finally:
        release.set()
        first.join(timeout)
        if second.ident is not None:
            second.join(timeout)

    assert not first.is_alive() and not second.is_alive()
    assert before_release == (1, 1, 1)
    assert show.call_count == drain.call_count == read.call_count == 2
    assert "pick the cup" in show.call_args_list[0].args[0]
    assert "walk forward" in show.call_args_list[1].args[0]
    assert dict([outcomes.get_nowait(), outcomes.get_nowait()]) == {
        "arm": "operator did not confirm the robot is ready",
        "go2": launch.return_value,
    }
    launch.assert_called_once_with(("go2",), requires_mcp=False)


def test_a_fresh_yes_starts_the_robot_once(terminal, launch):
    terminal(b"area clear?", before=b"n\n", reply=b"yes\n")

    assert environment().start((), requires_mcp=True) is launch.return_value
    launch.assert_called_once_with((), requires_mcp=True)


@pytest.mark.parametrize(("before", "during"), [(b"a\n", b""), (b"n/", b"a\n")])
def test_an_early_answer_cannot_pass_the_task(terminal, launch, before, during):
    terminal(b"couldn't tell:", before=before, during=during)

    assert human("pick the cup")(MagicMock()) == OperatorAnswer.NO
    launch.assert_not_called()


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
    mocker.patch("builtins.input", side_effect=typed)
    outcome = MagicMock()
    outcome.trajectory.final_answer = "Holding the cup."

    assert human("pick the cup")(outcome) == answer
