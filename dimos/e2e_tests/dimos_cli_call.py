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

import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import IO

import requests

MAX_REPORTED_LINES = 200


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


class DimosCliCall:
    process: subprocess.Popen[bytes] | None
    demo_args: list[str] | None = None
    mcp_port: int | None = None
    # The port DimSim serves scene commands on, for a DimSimClient on this side.
    dimsim_port: int | None = None
    # None: no --simulation flag (e.g. replay runs via --robot-ip fake).
    simulator: str | None = "mujoco"
    # Keep everything dimos prints in a log file, still echoed, so a failed launch can say why.
    keep_output: bool = False

    def __init__(self) -> None:
        self.process = None
        self.output_path: Path | None = None
        self._echo: threading.Thread | None = None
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
            stdout=subprocess.PIPE if self.keep_output else None,
            stderr=subprocess.STDOUT if self.keep_output else None,
        )
        if self.keep_output:
            handle, name = tempfile.mkstemp(prefix="dimos-launch-", suffix=".log")
            os.close(handle)
            self.output_path = Path(name)
            assert self.process.stdout is not None
            # The pipe and path are passed in: stop() clears self.process while this runs.
            self._echo = threading.Thread(
                target=self._echo_output, args=(self.process.stdout, self.output_path), daemon=True
            )
            self._echo.start()

    @staticmethod
    def _echo_output(pipe: IO[bytes], path: Path) -> None:
        with path.open("wb") as log:
            for line in pipe:
                sys.stderr.buffer.write(line)
                sys.stderr.buffer.flush()
                log.write(line)
                log.flush()

    def output(self) -> str:
        """Everything dimos printed, once it has exited, and where the log is kept.

        Nothing is picked out of it: which line holds the reason differs by failure.
        A log over ``MAX_REPORTED_LINES`` is cut to its end here; the file has all of it.
        """
        if self._echo is not None:
            self._echo.join(timeout=2.0)
        if self.output_path is None or not self.output_path.is_file():
            return ""
        lines = self.output_path.read_text(errors="replace").splitlines()
        if not any(line.strip() for line in lines):
            return ""
        cut = len(lines) - MAX_REPORTED_LINES
        shown = [f"... {cut} earlier lines are in the log ...", *lines[cut:]] if cut > 0 else lines
        return "\n".join([*shown, f"full output: {self.output_path}"])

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

        except Exception:
            # Clean up if something goes wrong
            if process.poll() is None:  # Process still running
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
            raise
        finally:
            if self._echo is not None:
                # The group is gone, so the pipe is at its end and the reader finishes.
                self._echo.join(timeout=2.0)
                assert process.stdout is not None
                process.stdout.close()
                # Keep the log of a launch that failed by itself; drop it for one we stopped.
                if self.output_path is not None and (process.returncode or 0) <= 0:
                    self.output_path.unlink(missing_ok=True)
