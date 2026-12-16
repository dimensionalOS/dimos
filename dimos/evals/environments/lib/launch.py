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

"""Finding and validating the dimos a live eval case drives."""

from collections.abc import Sequence
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

from dimos.constants import LAUNCH_ERROR_FILE
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.run_registry import RunEntry, list_runs
from dimos.e2e_tests.dimos_cli_call import DimosCliCall

_REGISTRY_POLL_S = 0.5


def attached_mcp_url() -> str:
    """The MCP endpoint of the newest running dimos, the one an attach drives; "" without one."""
    runs = list_runs(alive_only=True)  # oldest first: run IDs start with a timestamp
    return (runs[-1].mcp_url or "") if runs else ""


def report_launch_error(proc: DimosCliCall, resources: ExitStack) -> Path:
    """Have ``proc`` write the exception that ends it to a file ``resources`` removes.

    Call it before registering the stop of ``proc``, so the file outlives the process.
    """
    handle, name = tempfile.mkstemp(prefix="dimos-launch-error-", suffix=".json")
    os.close(handle)
    report = Path(name)
    resources.callback(report.unlink, missing_ok=True)
    proc.extra_env[LAUNCH_ERROR_FILE] = name
    return report


def launch_error(report: Path | None) -> str:
    """The exception ``dimos run`` reported before it exited, as ``Type: message``.

    Empty when it reported none: it was killed, or it exited without an exception.
    """
    if report is None:
        return ""
    try:
        error = json.loads(report.read_text())
    except (OSError, ValueError):
        return ""
    return f"{error['type']}: {error['message']}"


def launched_run(
    process: subprocess.Popen[bytes], deadline: float, error_report: Path | None = None
) -> RunEntry:
    """The run entry a launched ``dimos run`` registered for itself.

    The run entry is written once the blueprint is up, so this also waits out
    startup. Fails when the process exits first or the deadline passes.
    """
    while True:
        entry = next((run for run in list_runs(alive_only=True) if run.pid == process.pid), None)
        if entry is not None:
            return entry
        if process.poll() is not None:
            error = launch_error(error_report)
            raise RuntimeError(
                f"dimos exited with code {process.returncode} before registering its run"
                + (f": {error}" if error else "")
            )
        if time.monotonic() >= deadline:
            raise TimeoutError("dimos did not register its run before the launch deadline")
        time.sleep(_REGISTRY_POLL_S)


def launched_mcp_url(
    process: subprocess.Popen[bytes], deadline: float, error_report: Path | None = None
) -> str:
    """The MCP endpoint a launched ``dimos run`` registered for itself."""
    entry = launched_run(process, deadline, error_report)
    if entry.mcp_url is None:
        raise RuntimeError(f"dimos run {entry.run_id} has no McpServer in its blueprint")
    return entry.mcp_url


def wait_connectable(deadline: float, process: subprocess.Popen[bytes] | None = None) -> None:
    """Wait until the coordinator answers the ping a ``Dimos.connect()`` client starts with.

    The coordinator answers only after every module has started.
    """
    while True:
        try:
            CoordinatorRPC.connect(timeout=max(1.0, min(5.0, deadline - time.monotonic()))).stop()
            return
        except TimeoutError:
            if process is not None and process.poll() is not None:
                raise RuntimeError(
                    f"dimos exited with code {process.returncode} before it could be reached"
                ) from None
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    "no dimos coordinator answered before the launch deadline"
                ) from None


def validate_blueprints(names: Sequence[str]) -> None:
    """Validate the registry names passed to ``dimos run``."""
    # Resolving blueprints loads their optional robot dependencies.
    from dimos.robot.get_all_blueprints import get_by_name

    for name in names:
        get_by_name(name)
