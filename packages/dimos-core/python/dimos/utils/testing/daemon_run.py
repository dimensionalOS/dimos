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

"""Run a blueprint as a real daemon in its own folder, break it, and read what it left behind."""

from collections.abc import Iterator
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Any

import psutil

from dimos.constants import HUNG_TEST_TIMEOUT
from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV, kill_run_processes
from dimos.core.modules.faults import START_BEGINS
from dimos.utils.testing.domain_process import clean_env, run_in_workspace
from dimos.utils.testing.install import link_dimos
from dimos.utils.testing.waiting import wait_until

DIMOS = [sys.executable, "-m", "dimos.cli.dimos"]
_LAUNCH_TIMEOUT_S = 120

# A subprocess, because zenoh must not be opened in the pytest process.
_CALL_COORDINATOR = """
import json, sys
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC

method, kwargs = sys.argv[1], json.loads(sys.argv[2])
client = CoordinatorRPC.connect(timeout=30)
try:
    client.call(method, rpc_timeout=60, **kwargs)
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


class DaemonRun:
    """One `dimos run --daemon`. Its state, config and logs are all below `folder`."""

    def __init__(self, folder: Path, *run_args: str) -> None:
        self.folder = folder
        self._env = daemon_env(folder)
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
        except BaseException:
            self.kill()
            raise
        self.exit_status = launcher.returncode
        self.output = output_path.read_text()
        entries = self.registry_entries()
        self._coordinator_pid: int | None = entries[0]["pid"] if entries else None

    @property
    def log_dir(self) -> Path:
        logs = list((self.folder / "state/dimos/logs").glob("*/main.jsonl"))
        assert len(logs) == 1, f"Expected the log of one run, got {logs}:\n{self.output}"
        return logs[0].parent

    @property
    def run_id(self) -> str:
        return self.log_dir.name

    @property
    def coordinator_pid(self) -> int:
        assert self._coordinator_pid is not None, f"The daemon did not start:\n{self.output}"
        return self._coordinator_pid

    def registry_entries(self) -> list[dict[str, Any]]:
        runs = self.folder / "state/dimos/runs"
        return [json.loads(path.read_text()) for path in runs.glob("*.json")]

    def records(self, event: str | None = None, **fields: Any) -> list[dict[str, Any]]:
        """The records of main.jsonl, or those with this event and these fields."""
        wanted = fields if event is None else {"event": event, **fields}
        lines = (self.log_dir / "main.jsonl").read_text().splitlines(keepends=True)
        # A process may be halfway through the last line.
        records = [json.loads(line) for line in lines if line.endswith("\n")]
        return [r for r in records if all(r.get(key) == value for key, value in wanted.items())]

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

    def output_file(self, pid: int) -> Path:
        """The file that both stdout and stderr of a process point at."""
        files = {file.fd: file.path for file in psutil.Process(pid).open_files()}
        assert files.get(1) is not None and files.get(1) == files.get(2), files
        return Path(files[1])

    def cli(self, *args: str) -> subprocess.CompletedProcess[str]:
        """Run a command such as `dimos status` on this run."""
        return run_in_workspace([*DIMOS, *args], cwd=self.folder, env=self._env, timeout=60)

    def call_coordinator(self, method: str, **kwargs: Any) -> None:
        """Call `Coordinator/<method>` and wait until it returns."""
        client = run_in_workspace(
            [sys.executable, "-c", _CALL_COORDINATOR, method, json.dumps(kwargs)],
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
        for log in (self.folder / "state/dimos/logs").glob("*/main.jsonl"):
            kill_run_processes(log.parent.name)


@contextmanager
def daemon_run(folder: Path, *run_args: str) -> Iterator[DaemonRun]:
    """Start `dimos run <run_args> --daemon` in `folder`, and leave no process of it behind."""
    run = DaemonRun(folder, *run_args)
    try:
        yield run
    finally:
        run.kill()
