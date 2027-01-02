# Copyright 2025-2026 Dimensional Inc.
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

import contextlib
import os
import signal
import subprocess
import time
import warnings

import psutil
import requests


def wait_for_http(call: "DimosCliCall", url: str, timeout_s: float) -> None:
    """Poll `url` until it answers 2xx, failing fast when the process died."""
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            requests.get(url, timeout=2).raise_for_status()
            return
        except requests.RequestException:
            assert call.process is not None and call.process.poll() is None, (
                f"dimos exited with {call.process and call.process.returncode} before {url} came up"
            )
            if time.monotonic() > deadline:
                raise TimeoutError(f"{url} not reachable after {timeout_s} s") from None
            time.sleep(0.5)


def _group_runs(pgid: int) -> bool:
    """Whether a process of group `pgid` still runs.

    A zombie holds nothing, so it does not count. Where PID 1 does not reap, as in
    a container, an orphan that exited stays one.
    """
    try:
        os.killpg(pgid, 0)
    except (ProcessLookupError, PermissionError):
        # Empty. macOS can also deny the signal once the members have exited.
        return False
    for proc in psutil.process_iter(["status"]):
        try:
            if proc.info["status"] != psutil.STATUS_ZOMBIE and os.getpgid(proc.pid) == pgid:
                return True
        except (OSError, psutil.Error):
            pass  # It exited meanwhile.
    return False


def _wait_for_group(pgid: int, timeout: float) -> bool:
    """Whether every process of group `pgid` exited within `timeout` seconds."""
    deadline = time.monotonic() + timeout
    while _group_runs(pgid):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)
    return True


def _reap_group(pgid: int, timeout: float) -> None:
    """Wait for the processes of group `pgid` to exit. Kill those left after `timeout`."""
    if _wait_for_group(pgid, timeout):
        return
    warnings.warn(
        f"Processes of the dimos process group {pgid} still ran after its main process "
        "had exited. Killing them.",
        stacklevel=2,
    )
    with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(pgid, signal.SIGKILL)
    _wait_for_group(pgid, 5.0)


class DimosCliCall:
    process: subprocess.Popen[bytes] | None
    demo_args: list[str] | None = None
    mcp_port: int | None = None
    # The port DimSim serves scene commands on, for a DimSimClient on this side.
    dimsim_port: int | None = None
    # None: no --simulation flag (e.g. replay runs via --robot-ip fake).
    simulator: str | None = "mujoco"

    def __init__(self) -> None:
        self.process = None
        # Root-level CLI flags (before the subcommand), e.g. ["--robot-ip", "fake"].
        self.global_args: list[str] = []
        self.extra_env: dict[str, str] = {}

    def start(self) -> None:
        if self.demo_args is None:
            raise ValueError("Demo args must be set before starting the process.")

        args = list(self.demo_args)
        if len(args) == 1:
            args = ["run", *args]

        # Pin the MCP port for this test; an Agent in the blueprint
        # discovers the server's endpoint from the McpServer module. Blueprints
        # without an McpServer ignore the override.
        global_overrides: list[str] = list(self.global_args)
        env = os.environ.copy()
        env.update(self.extra_env)
        if self.mcp_port is not None:
            env["MCPSERVER__PORT"] = str(self.mcp_port)
        if self.dimsim_port is not None:
            env["GO2CONNECTION__DIMSIM__PORT"] = str(self.dimsim_port)
        if self.simulator is not None:
            global_overrides += ["--simulation", self.simulator]

        self.process = subprocess.Popen(
            [
                "dimos",
                *global_overrides,
                *args,
            ],
            start_new_session=True,
            env=env,
        )

    def stop(self) -> None:
        # Detach before signalling so stop() is idempotent: once the first
        # call reaps the process its pgid can be recycled, and a second
        # killpg could hit an unrelated process group.
        process, self.process = self.process, None
        if process is None:
            return

        try:
            # Send SIGTERM to the entire process group so child processes
            # (e.g. the mujoco viewer subprocess) are also terminated.
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                # The group is already gone: the process exited on its own
                # and an earlier poll()/wait() reaped it.
                return

            # Record the time when we sent the kill signal
            shutdown_start = time.time()

            # Wait for the process to terminate with a 30-second timeout
            try:
                process.wait(timeout=30)
                shutdown_duration = time.time() - shutdown_start

                # Verify it shut down in time
                assert shutdown_duration <= 30, (
                    f"Process took {shutdown_duration:.2f} seconds to shut down, "
                    f"which exceeds the 30-second limit"
                )
            except subprocess.TimeoutExpired:
                # If we reach here, the process didn't terminate in 30 seconds
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()  # Clean up
                raise AssertionError(
                    "Process did not shut down within 30 seconds after receiving SIGTERM"
                )

            # `dimos` can exit before its workers do: this SIGTERM also ends
            # multiprocessing's forkserver, after which the coordinator reads every
            # worker as exited and stops waiting for them. A worker that is still
            # stopping its modules keeps what they hold, such as the McpServer's
            # socket on the MCP port that the next test pins (Errno 98).
            _reap_group(process.pid, 30 - shutdown_duration)

        except Exception:
            # Clean up if something goes wrong
            if process.poll() is None:  # Process still running
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
            raise
