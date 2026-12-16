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
from pathlib import Path
import time
from types import SimpleNamespace
import uuid

import pytest

from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.run_registry import RunEntry
from dimos.e2e_tests.dimos_cli_call import MAX_REPORTED_LINES, DimosCliCall
from dimos.evals.environments.lib.launch import launched_mcp_url, launched_run, wait_connectable


def _entry(run_id: str, pid: int, mcp_url: str | None) -> RunEntry:
    return RunEntry(
        run_id=run_id, pid=pid, blueprint="t", started_at="now", log_dir="l", mcp_url=mcp_url
    )


@pytest.fixture(autouse=True)
def _registry(mocker, tmp_path):
    mocker.patch("dimos.core.run_registry.REGISTRY_DIR", tmp_path)
    mocker.patch("dimos.evals.environments.lib.launch._REGISTRY_POLL_S", 0.01)


@pytest.mark.skipif_flaky_in_ci
def test_returns_the_endpoint_registered_by_the_launched_process() -> None:
    # Another live dimos on a custom port must not be mistaken for ours.
    _entry("20260101-000001-aaaa-other", os.getppid(), "http://127.0.0.1:9992/mcp").save()
    process = SimpleNamespace(pid=os.getpid(), poll=lambda: None)

    def register_late() -> None:
        _entry("20260101-000002-bbbb-ours", os.getpid(), "http://127.0.0.1:9993/mcp").save()

    import threading

    threading.Timer(0.05, register_late).start()
    assert launched_mcp_url(process, time.monotonic() + 5.0) == "http://127.0.0.1:9993/mcp"


def test_fails_when_the_run_has_no_mcp_server() -> None:
    _entry("20260101-000001-aaaa-ours", os.getpid(), None).save()
    with pytest.raises(RuntimeError, match="no McpServer"):
        launched_mcp_url(SimpleNamespace(pid=os.getpid(), poll=lambda: None), time.monotonic() + 5)


def test_fails_when_the_process_exits_or_the_deadline_passes() -> None:
    exited = SimpleNamespace(pid=os.getpid(), poll=lambda: 3, returncode=3)
    with pytest.raises(RuntimeError, match="exited with code 3"):
        launched_mcp_url(exited, time.monotonic() + 5)
    alive = SimpleNamespace(pid=os.getpid(), poll=lambda: None)
    with pytest.raises(TimeoutError, match="launch deadline"):
        launched_mcp_url(alive, time.monotonic())


def test_a_run_without_mcp_server_is_still_found() -> None:
    _entry("20260101-000001-aaaa-ours", os.getpid(), None).save()
    entry = launched_run(SimpleNamespace(pid=os.getpid(), poll=lambda: None), time.monotonic() + 5)
    assert entry.run_id == "20260101-000001-aaaa-ours" and entry.mcp_url is None


def test_wait_connectable_retries_until_the_coordinator_answers(mocker) -> None:
    client = mocker.Mock()
    connect = mocker.patch(
        "dimos.evals.environments.lib.launch.CoordinatorRPC.connect",
        side_effect=[TimeoutError(), client],
    )
    wait_connectable(time.monotonic() + 5)
    assert connect.call_count == 2
    client.stop.assert_called_once()


def test_wait_connectable_times_out_with_no_coordinator_running(mocker) -> None:
    # A name no other coordinator answers, so a concurrent one cannot pass the ping.
    mocker.patch.object(CoordinatorRPC, "NAME", f"eval-test-{uuid.uuid4().hex}")
    with pytest.raises(TimeoutError, match="launch deadline"):
        wait_connectable(time.monotonic() + 1)


def test_wait_connectable_fails_when_dimos_exits_or_the_deadline_passes(mocker) -> None:
    mocker.patch(
        "dimos.evals.environments.lib.launch.CoordinatorRPC.connect", side_effect=TimeoutError()
    )
    exited = SimpleNamespace(poll=lambda: 3, returncode=3)
    with pytest.raises(RuntimeError, match="exited with code 3"):
        wait_connectable(time.monotonic() + 5, exited)
    with pytest.raises(TimeoutError, match="launch deadline"):
        wait_connectable(time.monotonic())


# What `dimos run` prints for each way a launch exits early, and the line that is the reason.
LAUNCH_FAILURES = {
    "missing module reference": (
        "Starting DimOS\nTraceback (most recent call last):\n"
        '  File "module_coordinator.py", line 1302, in _resolve_single_ref\n'
        '    raise Exception(_ref_msg(m, module_ref, s, "No module met that spec."))\n'
        "Exception: LeRobotPolicyModule has a module reference. No module met that spec.",
        "Exception: LeRobotPolicyModule has a module reference. No module met that spec.",
    ),
    "invalid module setting": (
        "Starting DimOS\nError: Invalid blueprint configuration: xarmconnection.ip: Field required",
        "Error: Invalid blueprint configuration: xarmconnection.ip: Field required",
    ),
    "missing dependency": (
        "Starting DimOS\nError: xArm vendor SDK unavailable: No module named 'xarm'.",
        "Error: xArm vendor SDK unavailable: No module named 'xarm'.",
    ),
    "unknown blueprint": (
        "Starting DimOS\nUnknown blueprint or module: no-such-blueprint\n"
        "Did you mean one of these?\n  go2-coordinator\n  unitree-go2-security\n  voice-input\n"
        "  flow-base-coordinator\n  demo-pico-body-tracking",
        "Unknown blueprint or module: no-such-blueprint",
    ),
    "two types on one stream": (
        "Starting DimOS\nTraceback (most recent call last):\n"
        "ValueError: Blueprint cannot start because there are conflicting streams.\n"
        "    - 'color_image' has conflicting types. Image in Camera, JointState in Picky",
        "ValueError: Blueprint cannot start because there are conflicting streams.",
    ),
    "reason followed by blank lines": (
        "Error: no route to robot\n\n\n",
        "Error: no route to robot",
    ),
}


def _failed_launch(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, printed: str) -> str:
    (tmp_path / "printed").write_text(printed)
    fake = tmp_path / "dimos"
    fake.write_text(f"#!/bin/sh\ncat {tmp_path / 'printed'} >&2\nexit 1\n")
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{tmp_path}:{os.environ['PATH']}")
    call = DimosCliCall()
    call.keep_output = True
    call.demo_args = ["run", "anything"]
    call.start()
    try:
        assert call.process is not None
        call.process.wait(timeout=10)
        with pytest.raises(RuntimeError) as raised:
            launched_run(call.process, time.monotonic() + 5, call.output)
    finally:
        call.stop()
        assert call.output_path is not None and call.output_path.exists()  # kept: it failed
        call.output_path.unlink()
    return str(raised.value)


@pytest.mark.parametrize(("printed", "reason"), LAUNCH_FAILURES.values(), ids=LAUNCH_FAILURES)
def test_a_launch_that_exits_early_reports_everything_it_printed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, printed: str, reason: str
) -> None:
    error = _failed_launch(tmp_path, monkeypatch, printed)

    head, *reported, log = error.splitlines()
    assert head == "dimos exited with code 1 before registering its run:"
    assert reported == printed.splitlines()
    assert reason in reported
    assert log.startswith("full output: ")


def test_a_launch_that_prints_nothing_reports_only_the_exit_code(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert _failed_launch(tmp_path, monkeypatch, "") == (
        "dimos exited with code 1 before registering its run"
    )


def test_a_reason_far_from_the_end_is_still_reported(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    printed = "\n".join(["Error: the reason", *(f"shutdown line {n}" for n in range(150))])

    assert "Error: the reason" in _failed_launch(tmp_path, monkeypatch, printed).splitlines()


def test_a_very_long_log_is_cut_and_says_where_the_rest_is(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    printed = "\n".join(f"line {number}" for number in range(MAX_REPORTED_LINES + 30))

    _, cut, *reported, log = _failed_launch(tmp_path, monkeypatch, printed).splitlines()

    assert cut == "... 30 earlier lines are in the log ..."
    assert reported == [f"line {number}" for number in range(30, MAX_REPORTED_LINES + 30)]
    assert log.startswith("full output: ")


def test_the_log_of_a_launch_we_stopped_is_removed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake = tmp_path / "dimos"
    fake.write_text("#!/bin/sh\necho up\nexec sleep 30\n")
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{tmp_path}:{os.environ['PATH']}")
    call = DimosCliCall()
    call.keep_output = True
    call.demo_args = ["run", "anything"]
    call.start()
    log = call.output_path
    assert log is not None
    call.stop()

    assert not log.exists()
