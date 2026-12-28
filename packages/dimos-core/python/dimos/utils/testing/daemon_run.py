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

"""Run a blueprint as a real `dimos run` in its own folder, break it, and read what it left behind."""

from collections.abc import Iterator
from contextlib import contextmanager, suppress
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
from typing import Any

import psutil

from dimos.constants import HUNG_TEST_TIMEOUT, RUN_SHUTDOWN_TIMEOUT
from dimos.core.coordination.process_lifecycle import (
    DIMOS_RUN_ID_ENV,
    is_pid_alive,
    kill_run_processes,
)
from dimos.core.log_pruning import RUN_LOG
from dimos.core.modules.faults import START_BEGINS
from dimos.utils.testing.domain_process import clean_env, run_in_workspace
from dimos.utils.testing.install import link_dimos
from dimos.utils.testing.waiting import wait_until

DIMOS = [sys.executable, "-m", "dimos.cli.dimos"]
_LAUNCH_TIMEOUT_S = 120

# Stands in for a login shell: it leads a session on the terminal, and dies of the hangup.
_SESSION_LEADER = """
import fcntl, signal, subprocess, sys, termios

# The tests may themselves run under nohup.
signal.signal(signal.SIGHUP, signal.SIG_DFL)
fcntl.ioctl(0, termios.TIOCSCTTY, 0)
subprocess.run(sys.argv[1:])
"""

# A subprocess, because zenoh must not be opened in the pytest process.
_CALL_COORDINATOR = """
import json, sys
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC

method, kwargs, rpc_timeout, error = sys.argv[1:]
client = CoordinatorRPC.connect(timeout=30)
try:
    client.call(method, rpc_timeout=float(rpc_timeout), **json.loads(kwargs))
except Exception as raised:
    if not error or error not in str(raised):
        raise
else:
    assert not error, f"{method} did not fail"
finally:
    client.stop()
"""


def daemon_env(folder: Path) -> dict[str, str]:
    """An environment that keeps the state, config and logs of a run below `folder`."""
    return clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "HOME": str(folder / "home"),
            "XDG_STATE_HOME": str(folder / "state"),
            "XDG_CONFIG_HOME": str(folder / "config"),
            # Not run from the checkout, so the logs go to the state folder.
            "PYTHONPATH": os.pathsep.join([link_dimos(folder), *sys.path]),
        }
    )


class Run:
    """One `dimos run`. Its state, config and logs are all below `folder`."""

    # What the run printed to its terminal.
    output = ""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        self._env = daemon_env(folder)

    def _log_dirs(self) -> set[Path]:
        return {
            log.parent
            for log in (self.folder / "state/dimos/logs").glob("*/main.jsonl*")
            if RUN_LOG.fullmatch(log.name) and log.is_file()
        }

    @property
    def log_dir(self) -> Path:
        logs = self._log_dirs()
        assert len(logs) == 1, f"Expected the log of one run, got {logs}:\n{self.output}"
        return logs.pop()

    @property
    def run_id(self) -> str:
        return self.log_dir.name

    def registry_entries(self) -> list[dict[str, Any]]:
        runs = self.folder / "state/dimos/runs"
        entries = []
        for path in runs.glob("*.json"):
            # A run can exit between listing its entry and reading it.
            with suppress(FileNotFoundError):
                entries.append(json.loads(path.read_text()))
        return entries

    def records(self, event: str | None = None, **fields: Any) -> list[dict[str, Any]]:
        """The records of main.jsonl, or those with this event and these fields."""
        wanted = fields if event is None else {"event": event, **fields}
        lines = (self.log_dir / "main.jsonl").read_text().splitlines(keepends=True)
        # A process may be halfway through the last line.
        records = [json.loads(line) for line in lines if line.endswith("\n")]
        return [
            record
            for record in records
            if all(record.get(key) == value for key, value in wanted.items())
        ]

    def wait_for_record(
        self, event: str, *, timeout: float = HUNG_TEST_TIMEOUT, **fields: Any
    ) -> dict[str, Any]:
        """The first record with this event and these fields."""
        wait_until(
            lambda: bool(self.records(event, **fields)),
            timeout=timeout,
            message=f"No record {event!r} with {fields} after {timeout} s",
        )
        return self.records(event, **fields)[0]

    def worker_pid(self, module: str) -> int:
        """The worker that a module of `dimos.core.modules.faults` last started in."""
        pid: int = self.records(START_BEGINS, module=module)[-1]["pid"]
        return pid

    def worker_output(self, module: str) -> Path:
        """The output file of the worker the module was last deployed to."""
        worker_id = self.records("Deployed module.", module=module)[-1]["worker_id"]
        return self.log_dir / f"stdio-worker-{worker_id}.log"

    def cli(self, *args: str) -> subprocess.CompletedProcess[str]:
        """Run a command such as `dimos status` on this run."""
        # Allow stop to escalate and report the outcome before killing its CLI.
        return run_in_workspace(
            [*DIMOS, *args],
            cwd=self.folder,
            env=self._env,
            timeout=RUN_SHUTDOWN_TIMEOUT + HUNG_TEST_TIMEOUT,
        )

    def call_coordinator(
        self, method: str, *, rpc_timeout: float = 60, error: str = "", **kwargs: Any
    ) -> None:
        """Call `Coordinator/<method>` and wait until it returns.

        With `error`, the call has to fail with a message that contains it.
        """
        self.run_python(_CALL_COORDINATOR, method, json.dumps(kwargs), str(rpc_timeout), error)

    def run_python(self, code: str, *args: str) -> None:
        """Run a separate client on this daemon's transport bus."""
        client = run_in_workspace(
            [sys.executable, "-c", code, *args],
            cwd=self.folder,
            env=self._env,
            timeout=100,
        )
        assert client.returncode == 0, client.stdout

    def processes(self) -> list[psutil.Process]:
        """The live processes that carry the run id. The watchdog of the run does not."""
        found = []
        for process in psutil.process_iter():
            try:
                if process.environ().get(DIMOS_RUN_ID_ENV) == self.run_id:
                    found.append(process)
            except (psutil.Error, OSError):
                continue
        return found

    def wait_until_gone(self, timeout: float) -> None:
        """Wait until no process of the run is left."""
        wait_until(
            lambda: not self.processes(),
            timeout=timeout,
            message=f"Processes of {self.run_id} are left after {timeout} s",
        )

    def kill(self) -> None:
        """Kill whatever is left of the run."""
        for folder in self._log_dirs():
            kill_run_processes(folder.name)


class DaemonRun(Run):
    """One `dimos run --daemon`."""

    def __init__(self, folder: Path, *run_args: str) -> None:
        super().__init__(folder)
        # A file, because the forkserver of the daemon keeps the output of the launcher open.
        output_path = folder / "run.log"
        try:
            with output_path.open("w") as output:
                launcher = subprocess.run(
                    [*DIMOS, "run", *run_args, "--daemon", "--viewer", "none"],
                    cwd=folder,
                    env=self._env,
                    stdin=subprocess.DEVNULL,
                    stdout=output,
                    stderr=output,
                    timeout=_LAUNCH_TIMEOUT_S,
                )
            self.exit_status = launcher.returncode
            self.output = output_path.read_text(errors="replace")
            entries = self.registry_entries()
            self._coordinator_pid: int | None = entries[0]["pid"] if entries else None
        except BaseException:
            self.kill()
            raise

    @property
    def coordinator_pid(self) -> int:
        assert self._coordinator_pid is not None, f"The daemon did not start:\n{self.output}"
        return self._coordinator_pid


class TerminalRun(Run):
    """One `dimos run` in the foreground of a terminal of its own."""

    def __init__(
        self, folder: Path, *run_args: str, nohup: bool = False, started: bool = True
    ) -> None:
        """With `started` False, do not wait for the modules to start, only for the log."""
        super().__init__(folder)
        self._terminal, slave = os.openpty()
        self._hung_up = threading.Event()
        command = [*(["nohup"] if nohup else []), *DIMOS, "run", *run_args, "--viewer", "none"]
        try:
            self._leader = subprocess.Popen(
                [sys.executable, "-c", _SESSION_LEADER, *command],
                cwd=folder,
                env=self._env,
                stdin=slave,
                stdout=slave,
                stderr=slave,
                start_new_session=True,
            )
        except BaseException:
            os.close(self._terminal)
            raise
        finally:
            os.close(slave)
        # A terminal that nobody reads fills up, and the run then waits in a print().
        self._reader = threading.Thread(target=self._read_terminal, daemon=True)
        try:
            self._reader.start()
            wait_until(
                lambda: self._is_up(started) or self._leader.poll() is not None,
                timeout=_LAUNCH_TIMEOUT_S,
                message="The run did not start",
            )
            assert self._leader.poll() is None, f"The run did not start:\n{self.output}"
            # `dimos run`, which is the coordinator of a foreground run.
            [self.coordinator] = psutil.Process(self._leader.pid).children()
        except BaseException:
            self.kill()
            raise

    def _is_up(self, started: bool) -> bool:
        has_log = bool(list((self.folder / "state/dimos/logs").glob("*/main.jsonl")))
        return has_log and (not started or bool(self.registry_entries()))

    def _read_terminal(self) -> None:
        # With a timeout, because a read that waits keeps the terminal open after its close.
        while not self._hung_up.is_set():
            if select.select([self._terminal], [], [], 0.1)[0]:
                try:
                    self.output += os.read(self._terminal, 65536).decode(errors="replace")
                except OSError:
                    # The run is gone.
                    return

    def hang_up(self) -> None:
        """Take the terminal away, as a dropped SSH connection does.

        The session leader dies of it, and the kernel then sends SIGHUP to every process of
        the run at once. A shell sends it to its job in the same way.
        """
        if not self._hung_up.is_set():
            self._hung_up.set()
            if self._reader.ident is not None:
                self._reader.join()
            os.close(self._terminal)
            self._leader.wait(timeout=HUNG_TEST_TIMEOUT)

    def processes(self) -> list[psutil.Process]:
        # The coordinator of a foreground run gives itself the run id, which is not in the
        # environment it started with.
        coordinator = [self.coordinator] if is_pid_alive(self.coordinator.pid) else []
        return [*super().processes(), *coordinator]

    def kill(self) -> None:
        if self._leader.poll() is None:
            with suppress(ProcessLookupError):
                os.killpg(self._leader.pid, signal.SIGKILL)
            self._leader.wait()
        elif self._hung_up.is_set() and is_pid_alive(self.coordinator.pid):
            # The session leader is already gone. Under nohup the coordinator survives it.
            with suppress(psutil.NoSuchProcess):
                self.coordinator.kill()
        super().kill()
        self.hang_up()


@contextmanager
def daemon_run(folder: Path, *run_args: str) -> Iterator[DaemonRun]:
    """Start `dimos run <run_args> --daemon` in `folder`, and leave no process of it behind."""
    run = DaemonRun(folder, *run_args)
    try:
        yield run
    finally:
        run.kill()


@contextmanager
def terminal_run(
    folder: Path, *run_args: str, nohup: bool = False, started: bool = True
) -> Iterator[TerminalRun]:
    """Start `dimos run <run_args>` on its own terminal, and leave no process of it behind."""
    run = TerminalRun(folder, *run_args, nohup=nohup, started=started)
    try:
        yield run
    finally:
        run.kill()
