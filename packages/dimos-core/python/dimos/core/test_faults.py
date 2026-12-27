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

"""Break a real `dimos run demo-faults --daemon` and check what is left of it."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
import json
import os
from pathlib import Path
import signal
import subprocess

import psutil
import pytest
from pytest_mock import MockerFixture

from dimos.constants import HUNG_TEST_TIMEOUT, RUN_SHUTDOWN_TIMEOUT, WORKER_SHUTDOWN_TIMEOUT
from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV, kill_run_processes
from dimos.core.coordination.python_worker import WORKER_UNRESPONSIVE
from dimos.core.coordination.worker_watcher import WORKER_DIED
from dimos.core.daemon import DAEMON_STATUS_FD_ENV
from dimos.core.modules.faults import (
    HOLDING_GIL,
    START_BEGINS,
    STOP_BEGINS,
    STOP_ENDS,
    TICK_RECEIVED,
    Faulty,
)
from dimos.core.process_output import OUTPUT_LIMIT
from dimos.core.run_state import RunState
from dimos.utils.callback_guard import CALLBACK_RAISED, REPORT_PERIOD_S
from dimos.utils.testing.daemon_run import DIMOS, Run, daemon_env, daemon_run, terminal_run
from dimos.utils.testing.waiting import wait_until

# The watchdog looks for a dead coordinator twice a second, then waits, then sweeps.
SWEEP_TIMEOUT_S = 10.0


def test_sigterm_lets_a_slow_stop_finish(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstop.stop-seconds", "3") as run:
        os.kill(run.coordinator_pid, signal.SIGTERM)
        run.wait_until_gone(timeout=20)

        assert len(run.records(STOP_BEGINS, module="SlowStop")) == 1
        assert len(run.records(STOP_ENDS, module="SlowStop")) == 1


def test_sigkill_of_the_coordinator_lets_a_slow_stop_finish(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstop.stop-seconds", "3") as run:
        worker = run.worker_pid("Ticker")
        assert {run.coordinator_pid, worker} <= {process.pid for process in run.processes()}

        os.kill(run.coordinator_pid, signal.SIGKILL)
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        assert len(run.records(STOP_ENDS, module="SlowStop")) == 1


def test_sigterm_to_a_worker_stops_its_modules(tmp_path: Path) -> None:
    release = tmp_path / "finish-stop"
    with daemon_run(
        tmp_path, "demo-faults", "--slowstop.stop-when-file-exists", str(release)
    ) as run:
        worker = run.worker_pid("SlowStop")
        try:
            os.kill(worker, signal.SIGTERM)
            run.wait_for_record(STOP_BEGINS, pid=worker)
            # A second one during the stop changes nothing.
            os.kill(worker, signal.SIGTERM)
        finally:
            release.touch()

        run.wait_for_record("Worker module stopped.", module="SlowStop")
        assert len(run.records(STOP_ENDS, pid=worker)) == 1
        death = run.wait_for_record(WORKER_DIED, pid=worker)
        assert (death["exit_code"], death["modules"]) == (0, ["SlowStop"])


def test_a_hangup_of_the_terminal_lets_a_slow_stop_finish(tmp_path: Path) -> None:
    with terminal_run(tmp_path, "demo-faults", "--slowstop.stop-seconds", "3") as run:
        worker = run.worker_pid("SlowStop")
        run.hang_up()
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        [received] = run.records("Received signal, shutting down")
        assert received["signal"] == signal.SIGHUP
        records = run.records()
        [stop_ends] = run.records(STOP_ENDS, pid=worker)
        [workers_shut_down] = run.records("All workers shut down")
        # The coordinator waited for its workers. It cannot once the forkserver is dead.
        assert records.index(stop_ends) < records.index(workers_shut_down)
        assert run.records(WORKER_DIED) == []
        assert run.registry_entries() == []
        # What the module printed after the hangup.
        outputs = [path.read_text() for path in run.log_dir.glob("stdio-worker-*.log")]
        assert "SlowStop stops\n" in outputs


def test_a_hangup_stops_the_modules_next_to_a_worker_that_does_not_answer(
    tmp_path: Path,
) -> None:
    flags = ("--faulty.hold-gil-after", "2", "--faulty.hold-gil-seconds", "60")
    with terminal_run(tmp_path, "demo-faults", *flags) as run:
        faulty = psutil.Process(run.worker_pid("Faulty"))
        run.wait_for_record(HOLDING_GIL, pid=faulty.pid)
        try:
            run.hang_up()
            for module in ("Ticker", "SlowStop", "SlowStart"):
                run.wait_for_record(STOP_ENDS, timeout=5, module=module)
            assert run.records(STOP_BEGINS, module="Faulty") == []
        finally:
            # Release the deliberately stalled worker before the general cleanup wait.
            with suppress(psutil.NoSuchProcess):
                faulty.kill()


def test_a_hangup_interrupts_a_blocked_constructor(tmp_path: Path) -> None:
    flags = ("--slowstart.construct-when-file-exists", str(tmp_path / "never"))
    with terminal_run(tmp_path, "demo-faults", *flags, started=False) as run:
        run.wait_for_record("Waiting in constructor")
        run.hang_up()
        run.wait_for_record("Received signal, shutting down", timeout=5, signal=signal.SIGHUP)
        run.wait_until_gone(timeout=RUN_SHUTDOWN_TIMEOUT)
        assert run.registry_entries() == []


def test_a_hangup_stops_modules_while_another_is_still_starting(tmp_path: Path) -> None:
    ready = tmp_path / "ready"
    flags = ("--slowstart.start-when-file-exists", str(ready))
    with terminal_run(tmp_path, "demo-faults", *flags, started=False) as run:
        wait_until(
            lambda: len(run.records(START_BEGINS)) == 4,
            timeout=HUNG_TEST_TIMEOUT,
            message="The modules did not begin to start",
        )
        run.hang_up()
        run.wait_for_record(STOP_ENDS, timeout=5, module="Ticker")
        ready.touch()
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        [received] = run.records("Received signal, shutting down")
        assert received["signal"] == signal.SIGHUP
        assert {record["module"] for record in run.records(STOP_ENDS)} == {
            "Ticker",
            "Faulty",
            "SlowStop",
            "SlowStart",
        }
        assert run.records(WORKER_DIED) == []
        assert run.registry_entries() == []


def test_a_hangup_does_not_need_the_output_files(tmp_path: Path) -> None:
    with terminal_run(tmp_path, "demo-faults") as run:
        [slow_stop] = run.records("Deployed module.", module="SlowStop")
        # Neither process can open its file.
        for name in ("coordinator", f"worker-{slow_stop['worker_id']}"):
            (run.log_dir / f"stdio-{name}.log").mkdir()
        run.hang_up()
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        assert len(run.records(STOP_ENDS)) == 4
        # The other workers have theirs.
        outputs = list(run.log_dir.glob("stdio-worker-*.log"))
        assert sorted(path.is_file() for path in outputs) == [False, True, True, True]


def test_a_run_under_nohup_survives_a_hangup(tmp_path: Path) -> None:
    with terminal_run(tmp_path, "demo-faults", nohup=True) as run:
        run.hang_up()
        ticks = len(run.records(TICK_RECEIVED))

        wait_until(
            lambda: len(run.records(TICK_RECEIVED)) >= ticks + 10,
            timeout=HUNG_TEST_TIMEOUT,
            message="The run received no ticks after the hangup",
        )
        assert run.coordinator.is_running()
        assert run.records("Received signal, shutting down") == []


def test_dimos_stop_leaves_no_entry_and_no_process(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        status = run.cli("status")
        assert status.returncode == 0, status.stdout
        assert run.run_id in status.stdout
        assert str(run.coordinator_pid) in status.stdout

        stop = run.cli("stop")
        assert stop.returncode == 0, stop.stdout
        assert run.registry_entries() == []
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)


def test_a_module_restarts_after_its_worker_was_killed(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        killed = run.worker_pid("Faulty")
        run.wait_for_record(TICK_RECEIVED, pid=killed)
        os.kill(killed, signal.SIGKILL)

        run.call_coordinator("restart_module_by_name", name="faulty")

        restarted = run.worker_pid("Faulty")
        assert restarted != killed
        run.wait_for_record(TICK_RECEIVED, pid=restarted)


def test_a_restart_whose_stop_hangs_fails_and_does_not_wedge_the_coordinator(
    tmp_path: Path,
) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstop.stop-seconds", "1e6") as run:
        worker = run.worker_pid("SlowStop")
        with ThreadPoolExecutor(max_workers=1) as pool:
            restart = pool.submit(
                run.call_coordinator,
                "restart_module_by_name",
                name="slowstop",
                rpc_timeout=WORKER_SHUTDOWN_TIMEOUT + 20,
                error="did not answer UndeployModuleRequest for SlowStop",
            )
            run.wait_for_record(STOP_BEGINS, pid=worker)
            # Far less than the restart waits for the stop().
            run.call_coordinator("list_modules", rpc_timeout=10)
            restart.result()

        [unresponsive] = run.records(WORKER_UNRESPONSIVE)
        assert (unresponsive["pid"], unresponsive["modules"]) == (worker, ["SlowStop"])
        death = run.wait_for_record(WORKER_DIED, pid=worker)
        assert death["signal"] == "SIGKILL"
        assert "The coordinator killed it" in death["hint"]
        wait_until(
            lambda: run.cli("status").returncode == 1,
            timeout=HUNG_TEST_TIMEOUT,
            message="dimos status does not report the killed worker",
        )
        assert "modules: SlowStop" in run.cli("status").stdout

        os.kill(run.coordinator_pid, signal.SIGTERM)
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)
        assert run.registry_entries() == []


def test_a_start_that_raises_fails_the_run(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstart.start-raises", "true") as run:
        assert run.exit_status == 1
        assert "SlowStart raises in start()" in run.output
        assert run.records(START_BEGINS, module="SlowStart")
        assert run.registry_entries() == []
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)


@pytest.mark.parametrize("process", ["coordinator", "worker-2"])
def test_a_daemon_that_cannot_keep_its_output_reports_it(tmp_path: Path, process: str) -> None:
    # This is the process that the launcher starts, so that the run id is known in advance.
    run_id = f"no-output-{process}-{os.getpid()}"
    (tmp_path / "state/dimos/logs" / run_id / f"stdio-{process}.log").mkdir(parents=True)
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd) as pipe:
        try:
            env = daemon_env(tmp_path) | {
                DIMOS_RUN_ID_ENV: run_id,
                DAEMON_STATUS_FD_ENV: str(write_fd),
            }
            with (tmp_path / "run.log").open("w") as output:
                daemon = subprocess.run(
                    [*DIMOS, "run", "demo-faults", "--daemon", "--viewer", "none"],
                    cwd=tmp_path,
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=output,
                    stderr=output,
                    pass_fds=(write_fd,),
                    timeout=120,
                )
        finally:
            os.close(write_fd)
            kill_run_processes(run_id)
        status = json.loads(pipe.readline())

    assert daemon.returncode == 1
    assert status["ok"] is False
    assert "IsADirectoryError" in status["error"]


def test_a_worker_prints_to_its_file_in_the_run_folder(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        first_file = run.worker_output("Faulty")
        _check_worker_output(run, first_file)

        run.call_coordinator("restart_module_by_name", name="faulty")

        restarted_file = run.worker_output("Faulty")
        assert restarted_file != first_file
        _check_worker_output(run, restarted_file)

        output_files = set(run.log_dir.glob("stdio-*.log"))
        assert {first_file, restarted_file, run.log_dir / "stdio-coordinator.log"} <= output_files
        events = {record["event"] for record in run.records()}
        for path in output_files:
            output = path.read_text()
            assert [event for event in events if event in output] == []


def _check_worker_output(run: Run, path: Path) -> None:
    # Startup output goes to the terminal. Trigger the faults after redirection.
    run.run_python("""
from dimos.porcelain.dimos import Dimos
app = Dimos.connect(timeout=30)
try:
    app.Faulty.print_and_raise_in_thread()
finally:
    app.stop()
""")
    run.wait_for_record(TICK_RECEIVED, pid=run.worker_pid("Faulty"))
    wait_until(
        lambda: (
            "Faulty prints to stderr" in path.read_text()
            and "RuntimeError: Faulty raises in a thread" in path.read_text()
        ),
        timeout=30,
        message=f"The output of the faults is not in {path}",
    )


def test_the_output_of_a_dead_worker_is_cut(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        worker = run.worker_pid("Faulty")
        path = run.worker_output("Faulty")
        os.kill(worker, signal.SIGKILL)
        # What it could have printed after its last check.
        with path.open("ab") as file:
            file.write(b"x" * (OUTPUT_LIMIT + 1))

        run.call_coordinator("restart_module_by_name", name="faulty")

        assert path.stat().st_size == 0
        assert path.with_name(f"{path.name}.1").stat().st_size == OUTPUT_LIMIT


@pytest.mark.parametrize(
    ("flags", "callback"),
    [
        ((), "Faulty._on_tick"),
        # rx stands between the stream and the callback there, so its name is not known.
        (("--faulty.callback-through-observable", "true"), None),
        (("--transport", "lcm"), "Faulty._on_tick"),
    ],
    ids=["zenoh", "observable", "lcm"],
)
def test_a_callback_that_raises_is_logged(
    tmp_path: Path, flags: tuple[str, ...], callback: str | None
) -> None:
    with daemon_run(tmp_path, "demo-faults", "--faulty.callback-raises", "true", *flags) as run:
        worker = run.worker_pid("Faulty")
        wait_until(
            lambda: len(run.records(TICK_RECEIVED, pid=worker)) >= 5,
            timeout=HUNG_TEST_TIMEOUT,
            message="Faulty did not receive 5 ticks",
        )
        ticks = run.records(TICK_RECEIVED, pid=worker)
        failures = run.records(CALLBACK_RAISED, module="Faulty", stream="tick")

        # A record stands for the failures of many ticks.
        assert failures[0]["failures"] == 1
        assert len(failures) < len(ticks)
        assert failures[0].get("callback") == callback
        assert "ValueError: Faulty raises in its callback on tick" in failures[0]["exception"]
        # The thread that calls back outlived each failure.
        assert len({tick["thread"] for tick in ticks}) == 1
        # Nothing else printed the exception. zenoh used to.
        assert run.worker_output("Faulty").read_text() == ""


def test_later_failures_of_a_callback_are_summed_up(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--faulty.callback-raises", "true") as run:
        wait_until(
            lambda: len(run.records(CALLBACK_RAISED)) >= 2,
            timeout=REPORT_PERIOD_S + 10,
            message="No second record of the failures",
        )
        first, second = run.records(CALLBACK_RAISED)[:2]

        assert first["failures"] == 1
        assert second["failures"] > 1
        assert "ValueError: Faulty raises in its callback on tick" in second["exception"]


def test_a_worker_that_dies_is_logged_and_shown_by_status(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        worker = run.worker_pid("Faulty")
        os.kill(worker, signal.SIGSEGV)

        death = run.wait_for_record(WORKER_DIED, pid=worker)
        assert (death["pid"], death["signal"], death["modules"]) == (worker, "SIGSEGV", ["Faulty"])
        wait_until(
            lambda: any(
                entry.pid == worker and entry.exit is not None
                for state in RunState.load_all(run.log_dir)
                for entry in state.workers
            ),
            timeout=HUNG_TEST_TIMEOUT,
            message="Worker exit was not saved to the state file",
        )
        status = run.cli("status")
        assert status.returncode == 1, status.stdout
        assert f"worker {death['worker_id']} (PID {worker}), SIGSEGV" in status.stdout
        assert "modules: Faulty" in status.stdout
        [state] = RunState.load_all(run.log_dir)
        assert {
            tuple(worker_state.modules): worker_state.exit is not None
            for worker_state in state.workers
        } == {
            ("Ticker",): False,
            ("Faulty",): True,
            ("SlowStop",): False,
            ("SlowStart",): False,
        }

        # The restart replaces the dead worker.
        run.call_coordinator("restart_module_by_name", name="faulty")
        wait_until(
            lambda: run.cli("status").returncode == 0,
            timeout=HUNG_TEST_TIMEOUT,
            message="dimos status still reports a dead worker",
        )
        assert len(run.records(WORKER_DIED)) == 1


def test_exits_that_were_asked_for_are_not_logged_as_deaths(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        first = run.worker_pid("Faulty")
        run.call_coordinator("restart_module_by_name", name="faulty")
        assert run.worker_pid("Faulty") != first
        status = run.cli("status")
        assert status.returncode == 0, status.stdout
        assert "Dead:" not in status.stdout

        stop = run.cli("stop")
        assert stop.returncode == 0, stop.stdout
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        assert run.records(WORKER_DIED) == []


def test_a_pid_that_went_to_another_process_is_not_a_run(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        (entry_path,) = (tmp_path / "state/dimos/runs").glob("*.json")
        entry = json.loads(entry_path.read_text())
        assert entry["pid_identity"]
        os.kill(run.coordinator_pid, signal.SIGKILL)
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)

        # As after a power cut: the entry is left, and another process has its PID.
        with subprocess.Popen(["sleep", "300"]) as other:
            try:
                entry_path.write_text(json.dumps(entry | {"pid": other.pid}))

                status = run.cli("status")
                assert status.returncode == 0, status.stdout
                assert "No running DimOS instance" in status.stdout
                stop = run.cli("stop")
                assert stop.returncode == 1, stop.stdout
                assert "No running DimOS instance" in stop.stdout
                assert other.poll() is None

                # An entry of an older version has no identity. It is listed, and a process
                # that started after the run is not signalled.
                legacy = {
                    "pid": other.pid,
                    "pid_identity": None,
                    "started_at": "2000-01-01T00:00:00",
                }
                entry_path.write_text(json.dumps(entry | legacy))
                assert run.run_id in run.cli("status").stdout
                stop = run.cli("stop")
                assert stop.returncode == 1, stop.stdout
                assert "Cannot verify" in stop.stdout
                assert other.poll() is None
            finally:
                other.kill()


def test_unloading_faulty_cancels_pending_timers(mocker: MockerFixture) -> None:
    faulty = Faulty(stderr_after=60)
    mocker.patch.object(faulty.tick, "subscribe")
    try:
        faulty.start()
        assert faulty._timers is not None
        [timer] = faulty._timers
        assert timer.is_alive()
    finally:
        faulty.stop()
    assert not timer.is_alive()
