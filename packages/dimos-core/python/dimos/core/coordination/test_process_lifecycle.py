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

import os
import subprocess
import sys
import time
import uuid

import psutil
import pytest
from pytest_mock import MockerFixture

from dimos.core.coordination.process_lifecycle import (
    DIMOS_RUN_ID_ENV,
    is_pid_alive,
    kill_run_processes,
    process_identity,
    spawn_watchdog,
    wait_for_pid_exit,
)
from dimos.utils.testing.waiting import wait_until


def _wait_gone(proc: subprocess.Popen, timeout: float = 3.0) -> bool:
    try:
        proc.wait(timeout=timeout)
        return True
    except subprocess.TimeoutExpired:
        return False


@pytest.fixture
def run_id() -> str:
    return f"test-{uuid.uuid4().hex[:12]}"


@pytest.fixture
def spawn_tagged():
    """Factory that spawns subprocesses tagged with an env var; auto-cleans."""
    procs: list[subprocess.Popen[bytes]] = []

    def _spawn(
        rid: str,
        code: str = "import time; time.sleep(60)",
        *,
        env_var: str = DIMOS_RUN_ID_ENV,
    ) -> subprocess.Popen[bytes]:
        env = {**os.environ, env_var: rid}
        proc = subprocess.Popen(
            [sys.executable, "-c", code],
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        procs.append(proc)
        return proc

    yield _spawn

    for proc in procs:
        if proc.poll() is None:
            proc.kill()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                pass


_PRINT_IDENTITY = """
import sys
from dimos.core.coordination.process_lifecycle import process_identity

print(process_identity(int(sys.argv[1])))
"""


def test_process_identity_is_the_same_from_every_process_and_differs_between_processes(
    spawn_tagged, run_id
):
    first = spawn_tagged(run_id)
    # A start time is counted in clock ticks.
    time.sleep(2 / os.sysconf("SC_CLK_TCK"))
    second = spawn_tagged(run_id)

    read_elsewhere = subprocess.run(
        [sys.executable, "-c", _PRINT_IDENTITY, str(first.pid)],
        capture_output=True,
        text=True,
        check=True,
    )

    assert process_identity(first.pid) == read_elsewhere.stdout.strip()
    assert process_identity(first.pid) != process_identity(second.pid)


_ODD_NAME = """
import time

# 16 bytes. The kernel keeps 15, which ends inside the last character.
with open("/proc/self/comm", "wb") as comm:
    comm.write(b"a) (b c) 12345" + "\u00e9".encode())
print("named", flush=True)
time.sleep(60)
"""


@pytest.mark.skipif(sys.platform != "linux", reason="reads /proc")
def test_process_identity_reads_any_process_name():
    odd = subprocess.Popen(
        [sys.executable, "-c", _ODD_NAME], stdout=subprocess.PIPE, env=os.environ
    )
    try:
        assert odd.stdout is not None
        assert odd.stdout.readline() == b"named\n"
        with open(f"/proc/{odd.pid}/comm", "rb") as comm:
            assert comm.read() == b"a) (b c) 12345\xc3\n"

        boot_id, _, start_ticks = (process_identity(odd.pid) or "").partition(":")
        assert len(boot_id) == 36
        assert start_ticks.isdigit()
    finally:
        odd.kill()
        odd.wait()


def test_process_identity_of_a_missing_process_is_none():
    assert process_identity(2_000_000_000) is None


def test_kill_run_processes_kills_only_matching_run_id(spawn_tagged, run_id):
    other_id = f"test-{uuid.uuid4().hex[:12]}"
    a1 = spawn_tagged(run_id)
    a2 = spawn_tagged(run_id)
    b = spawn_tagged(other_id)

    killed = kill_run_processes(run_id)
    assert killed == 2
    assert _wait_gone(a1)
    assert _wait_gone(a2)
    # The other child must still be alive.
    assert b.poll() is None


def test_kill_run_processes_matches_custom_env_var(spawn_tagged, run_id):
    # `a` is tagged with a custom var, `b` with the default DIMOS_RUN_ID.
    # Sweeping on the custom var must hit `a` and leave `b` (whose custom var
    # is the ambient pytest tag, not run_id) alone.
    a = spawn_tagged(run_id, env_var="DIMOS_PYTEST_RUN_ID")
    b = spawn_tagged(run_id)

    killed = kill_run_processes(run_id, env_var="DIMOS_PYTEST_RUN_ID")
    assert killed == 1
    assert _wait_gone(a)
    assert b.poll() is None


def test_kill_run_processes_no_match_returns_zero(run_id: str) -> None:
    assert kill_run_processes(run_id) == 0


def test_kill_run_processes_excludes_current_process(
    monkeypatch: pytest.MonkeyPatch, run_id: str
) -> None:
    # Tag ourselves with a run id; kill_run_processes must skip self.
    monkeypatch.setenv(DIMOS_RUN_ID_ENV, run_id)
    assert kill_run_processes(run_id) == 0


def test_kill_run_processes_respects_explicit_exclude_pids(spawn_tagged, run_id):
    keeper = spawn_tagged(run_id)
    target = spawn_tagged(run_id)

    killed = kill_run_processes(run_id, exclude_pids=[keeper.pid])
    assert killed == 1
    assert _wait_gone(target)
    assert keeper.poll() is None


def test_kill_run_processes_escalates_to_sigkill_on_sigterm_ignorer(spawn_tagged, run_id):
    # A subprocess that ignores SIGTERM. We kill it via kill_run_processes
    # with a short term_timeout so it escalates to SIGKILL.
    code = "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(60)"
    proc = spawn_tagged(run_id, code=code)
    # Give the child a moment to install the SIG_IGN handler.
    time.sleep(0.3)
    killed = kill_run_processes(run_id, term_timeout=0.3, kill_timeout=2.0)
    assert killed == 1
    assert _wait_gone(proc, timeout=3.0)


def test_kill_run_processes_tolerates_psutil_errors(mocker: MockerFixture, run_id: str) -> None:
    # All psutil access errors should be swallowed, not raised.
    bad = mocker.MagicMock(spec=psutil.Process)
    bad.info = {"pid": 99999999}
    bad.environ.side_effect = psutil.AccessDenied(pid=99999999)
    mocker.patch("psutil.process_iter", return_value=[bad])

    assert kill_run_processes(run_id) == 0


def test_kill_run_processes_continues_past_a_system_error_from_environ(
    mocker: MockerFixture, run_id: str
) -> None:
    # psutil's proc_environ has raised SystemError on macOS. The processes around it still match.
    table = [mocker.MagicMock(spec=psutil.Process) for _ in range(3)]
    for pid, proc in enumerate(table, start=99999990):
        proc.info = {"pid": pid}
        proc.environ.return_value = {DIMOS_RUN_ID_ENV: run_id}
    table[1].environ.side_effect = SystemError("proc_environ")
    mocker.patch("psutil.process_iter", return_value=table)

    assert kill_run_processes(run_id) == 2
    assert [proc.terminate.call_count for proc in table] == [1, 0, 1]


def test_wait_for_pid_exit_returns_when_pid_gone():
    # Spawn a short-lived child, wait for it.
    proc = subprocess.Popen(
        [sys.executable, "-c", "pass"],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    proc.wait(timeout=2)
    # PID is now gone — wait_for_pid_exit should return immediately.
    start = time.monotonic()
    wait_for_pid_exit(proc.pid, poll_interval=0.1)
    assert time.monotonic() - start < 0.5


def test_wait_for_pid_exit_does_not_wait_for_parent_to_reap_child(mocker):
    with subprocess.Popen([sys.executable, "-c", "raise SystemExit(23)"]) as child:
        wait_until(lambda: psutil.Process(child.pid).status() == psutil.STATUS_ZOMBIE, timeout=5)
        mocker.patch(
            "dimos.core.coordination.process_lifecycle.time.sleep",
            side_effect=AssertionError("A zombie has already exited"),
        )

        wait_for_pid_exit(child.pid)

        assert not is_pid_alive(child.pid)
        assert child.wait(timeout=1) == 23


def test_is_pid_alive_treats_inaccessible_process_as_alive(mocker):
    mocker.patch("psutil.Process", side_effect=psutil.AccessDenied(pid=123))

    assert is_pid_alive(123)


def test_spawn_watchdog_sweeps_on_parent_death(spawn_tagged, run_id):
    # The sleeper is tagged with run_id and should be swept by the watchdog
    # once the helper (acting as "main") dies.
    sleeper = spawn_tagged(run_id)
    # The helper becomes "main": it spawns the watchdog pointing at its own
    # pid, then sleeps. Killing it should trigger the watchdog sweep.
    helper_code = (
        "import subprocess, sys, time, os; "
        f"subprocess.Popen([sys.executable, '-m', 'dimos.core.coordination.watchdog_main', str(os.getpid()), {run_id!r}], "
        "start_new_session=True, close_fds=True, "
        "stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); "
        "time.sleep(30)"
    )
    helper = spawn_tagged(run_id, code=helper_code)

    # Wait a moment for the watchdog to start polling.
    time.sleep(1.0)
    assert sleeper.poll() is None
    helper.kill()
    helper.wait(timeout=2)

    # Watchdog should detect helper death and sweep within a few seconds.
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        if sleeper.poll() is not None:
            break
        time.sleep(0.1)
    assert sleeper.poll() is not None, "watchdog did not sweep the sleeper"


def test_spawn_watchdog_strips_run_id_env(mocker: MockerFixture, run_id: str) -> None:
    mocker.patch.dict(os.environ, {DIMOS_RUN_ID_ENV: run_id})
    popen_mock = mocker.patch("dimos.core.coordination.process_lifecycle.subprocess.Popen")
    popen_mock.return_value = mocker.MagicMock(pid=12345)
    spawn_watchdog(run_id)

    kwargs = popen_mock.call_args.kwargs
    assert DIMOS_RUN_ID_ENV not in kwargs["env"]
    assert kwargs["env"]["DIMOS_WATCHDOG_TARGET_ENV"] == DIMOS_RUN_ID_ENV
    assert kwargs["start_new_session"] is True


def test_spawn_watchdog_custom_env_var(mocker: MockerFixture, run_id: str) -> None:
    # With a custom tag var, the sidecar gets that var stripped from its own
    # env and its name forwarded via DIMOS_WATCHDOG_TARGET_ENV; the default
    # run-id var is left untouched.
    custom = "DIMOS_PYTEST_RUN_ID"
    mocker.patch.dict(os.environ, {custom: run_id, DIMOS_RUN_ID_ENV: "other"})
    popen_mock = mocker.patch("dimos.core.coordination.process_lifecycle.subprocess.Popen")
    popen_mock.return_value = mocker.MagicMock(pid=12345)
    spawn_watchdog(run_id, env_var=custom)

    kwargs = popen_mock.call_args.kwargs
    assert custom not in kwargs["env"]
    assert kwargs["env"]["DIMOS_WATCHDOG_TARGET_ENV"] == custom
    assert kwargs["env"][DIMOS_RUN_ID_ENV] == "other"
