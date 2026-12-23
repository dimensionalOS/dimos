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

import json
import os
from pathlib import Path
import signal
import subprocess

from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV, kill_run_processes
from dimos.core.daemon import DAEMON_STATUS_FD_ENV
from dimos.core.modules.faults import START_BEGINS, STOP_BEGINS, STOP_ENDS, TICK_RECEIVED
from dimos.core.process_output import OUTPUT_LIMIT
from dimos.utils.testing.daemon_run import DIMOS, daemon_env, daemon_run
from dimos.utils.testing.waiting import wait_until

# The watchdog looks for a dead coordinator twice a second, then waits, then sweeps.
SWEEP_TIMEOUT_S = 10.0


def test_sigterm_lets_a_slow_stop_finish(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstop.stop-seconds", "3") as run:
        os.kill(run.coordinator_pid, signal.SIGTERM)
        run.wait_until_gone(timeout=20)

        assert len(run.records(STOP_BEGINS, module="SlowStop")) == 1
        assert len(run.records(STOP_ENDS, module="SlowStop")) == 1


def test_sigkill_of_the_coordinator_leaves_no_process(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults") as run:
        worker = run.worker_pid("Ticker")
        assert {run.coordinator_pid, worker} <= {process.pid for process in run.processes()}

        os.kill(run.coordinator_pid, signal.SIGKILL)
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)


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


def test_a_start_that_raises_fails_the_run(tmp_path: Path) -> None:
    with daemon_run(tmp_path, "demo-faults", "--slowstart.start-raises", "true") as run:
        assert run.exit_status == 1
        assert "SlowStart raises in start()" in run.output
        assert run.records(START_BEGINS, module="SlowStart")
        assert run.registry_entries() == []
        run.wait_until_gone(timeout=SWEEP_TIMEOUT_S)


def test_a_daemon_that_cannot_keep_its_output_reports_it(tmp_path: Path) -> None:
    # This is the process that the launcher starts, so that the run id is known in advance.
    run_id = f"no-output-{os.getpid()}"
    (tmp_path / "state/dimos/logs" / run_id / "stdio-coordinator.log").mkdir(parents=True)
    read_fd, write_fd = os.pipe()
    env = daemon_env(tmp_path) | {DIMOS_RUN_ID_ENV: run_id, DAEMON_STATUS_FD_ENV: str(write_fd)}
    try:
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
    with os.fdopen(read_fd) as pipe:
        status = json.loads(pipe.readline())

    assert daemon.returncode == 1
    assert status["ok"] is False
    assert "IsADirectoryError" in status["error"]


def test_a_worker_prints_to_its_file_in_the_run_folder(tmp_path: Path) -> None:
    # The delay is longer than the rest of the startup, which prints to the terminal.
    with daemon_run(
        tmp_path,
        "demo-faults",
        *("--faulty.stderr-after", "5"),
        *("--faulty.thread-exception-after", "5"),
    ) as run:
        first = run.worker_pid("Faulty")
        first_file = run.output_file(first)
        _wait_for_output(first_file)

        run.call_coordinator("restart_module_by_name", name="faulty")

        restarted = run.worker_pid("Faulty")
        restarted_file = run.output_file(restarted)
        assert restarted_file != first_file
        _wait_for_output(restarted_file)

        # Each worker logged ticks after it let go of the terminal.
        assert run.records(TICK_RECEIVED, pid=first)
        assert run.records(TICK_RECEIVED, pid=restarted)
        output_files = set(run.log_dir.glob("stdio-*.log"))
        assert {first_file, restarted_file, run.output_file(run.coordinator_pid)} <= output_files
        events = {record["event"] for record in run.records()}
        for path in output_files:
            output = path.read_text()
            assert [event for event in events if event in output] == []


def _wait_for_output(path: Path) -> None:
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
        path = run.output_file(worker)
        os.kill(worker, signal.SIGKILL)
        # What it could have printed after its last check.
        with path.open("ab") as file:
            file.write(b"x" * (OUTPUT_LIMIT + 1))

        run.call_coordinator("restart_module_by_name", name="faulty")

        assert path.stat().st_size == 0
        assert path.with_name(f"{path.name}.1").stat().st_size == OUTPUT_LIMIT
