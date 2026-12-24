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

"""Check and run a program: ``validate_program`` checks it imports only
``math``, stays inside its namespace and defines ``run(robot, task)``;
``run_program`` runs it in a fresh ``python -I`` process with a hard timeout.
From a shell, on the stack running on this machine:
``python -m dimos.manipulation.code_policy.runner program.py --task "..."``."""

from __future__ import annotations

import argparse
import ast
from collections.abc import Mapping, Sequence
from concurrent.futures import ThreadPoolExecutor, wait
from contextlib import suppress
import dataclasses
import importlib
import json
import math
from operator import attrgetter
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, BinaryIO, Literal

from pydantic import BaseModel

from dimos.cli.environment import set_domain_env
from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.global_config import global_config
from dimos.core.run_registry import adopt_workspace_pinned_domain, list_runs
from dimos.manipulation.code_policy import candidate
from dimos.manipulation.code_policy.api import (
    TRACE_NAME,
    BackendFactory,
    Robot,
    RobotBackend,
    RobotCallError,
    RunStoppedError,
)

ProgramStatus = Literal["completed", "raised", "timeout"]

# The backend factory that attaches to the DimOS stack running on this machine.
LIVE_BACKEND = "dimos.manipulation.code_policy.backend:backend"
# How long a program may run before it is killed, seconds.
DEFAULT_TIMEOUT_S = 120.0
# How often the broker repeats a cancel until the interrupted call has returned, seconds.
_STOP_POLL_S = 0.2
# How often the runner checks whether the broker has exited, seconds. A stop wakes it at once.
_EXIT_POLL_S = 0.05


def validate_program(text: str) -> None:
    """Raise ``ValueError`` unless ``text`` parses, imports only ``math``, passes
    ``candidate.check_program`` and defines a top-level ``run`` taking two arguments."""
    try:
        tree = ast.parse(text)
    except SyntaxError as error:
        raise ValueError(f"program does not parse: {error}") from error
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported = [alias.name for alias in node.names]
        elif isinstance(node, ast.ImportFrom):
            imported = [node.module or ""]
        else:
            continue
        for name in imported:
            if name != "math":
                raise ValueError(f"program imports {name!r}; only math may be imported")
    candidate.check_program(tree)
    runs = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "run"]
    if len(runs) != 1 or len(runs[0].args.args) != 2:
        raise ValueError("program must define run(robot, task) at the top level")


class ProgramOutcome(BaseModel):
    """How one program run ended. ``error`` is the traceback when it raised
    or a note when it was killed; ``duration_s`` counts the program's own run
    time, not the process start-up."""

    status: ProgramStatus
    error: str = ""
    duration_s: float


_BOOTSTRAP = (
    f"import sys; sys.path.insert(0, {str(DIMOS_PROJECT_ROOT)!r}); "
    "from dimos.manipulation.code_policy.runner import run_child; run_child(sys.argv[1:])"
)


def run_program(
    program_path: Path,
    run_dir: Path,
    task: str,
    timeout_s: float,
    backend_factory: str,
    env: Mapping[str, str] | None = None,
    stop: threading.Event | None = None,
) -> ProgramOutcome:
    """Run a confined candidate with a trusted robot backend on the configured bus.

    The broker owns the backend and its cleanup. Closing its control pipe interrupts
    the candidate, including when the calling process disappears.
    """
    if not math.isfinite(timeout_s) or timeout_s <= 0:
        raise ValueError("timeout_s must be positive and finite")
    run_dir.mkdir(parents=True, exist_ok=True)
    trace = run_dir / TRACE_NAME
    trace.unlink(missing_ok=True)
    outcome_path = run_dir / "outcome.json"
    outcome_path.unlink(missing_ok=True)
    command = [
        sys.executable,
        "-I",
        "-c",
        _BOOTSTRAP,
        str(program_path),
        str(run_dir),
        task,
        backend_factory,
    ]
    log_path = run_dir / "program.log"
    stop = stop or threading.Event()
    started = time.monotonic()
    granted = False
    interrupted = False
    with (
        log_path.open("wb") as log,
        subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=log,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        ) as broker,
    ):
        assert broker.stdin is not None
        try:
            while broker.poll() is None:
                remaining = timeout_s - (time.monotonic() - started)
                if remaining <= 0 or stop.is_set():
                    interrupted = True
                    break
                if not granted and trace.is_file():
                    # Once authorized, only the broker can stop the robot and restore the map.
                    granted = True
                    broker.stdin.write(b"G")
                    broker.stdin.flush()
                stop.wait(min(remaining, _EXIT_POLL_S))
        finally:
            broker.stdin.close()
            if not granted and broker.poll() is None:
                broker.kill()
            broker.wait()
    if broker.returncode and (granted or not interrupted):
        raise RuntimeError(f"program broker failed (exit {broker.returncode}); see {log_path}")
    if stop.is_set():
        raise RunStoppedError("the run was stopped while the program was running")
    if outcome_path.is_file():
        return ProgramOutcome.model_validate_json(outcome_path.read_text())
    if not granted:
        raise RuntimeError(
            f"the program backend was unavailable before the timeout; see {log_path}"
        )
    if not interrupted:
        raise RuntimeError(f"program broker exited without an outcome; see {log_path}")
    return ProgramOutcome(
        status="timeout",
        error=f"killed after {timeout_s} s",
        duration_s=time.monotonic() - started,
    )


def _serve(
    process: subprocess.Popen[bytes],
    robot: Robot,
    program: Path,
    task: str,
    stopped: threading.Event,
) -> ProgramOutcome:
    """Translate bounded JSON requests into calls to the published program API."""
    assert process.stdin is not None and process.stdout is not None
    methods = {name: attrgetter(name)(robot) for name in candidate.METHODS}
    if process.stdout.readline(candidate.MAX_MESSAGE_BYTES + 1) != b'{"ready": true}\n':
        raise RuntimeError("candidate failed to initialize its sandbox")
    request = {"source": program.read_text(), "name": program.name, "task": task}
    process.stdin.write(json.dumps(request).encode() + b"\n")
    process.stdin.flush()
    started = time.monotonic()
    while not stopped.is_set():
        line = process.stdout.readline(candidate.MAX_MESSAGE_BYTES + 1)
        if not line or len(line) > candidate.MAX_MESSAGE_BYTES:
            break
        message = json.loads(line)
        if stopped.is_set():
            break
        duration = time.monotonic() - started
        if message == {"done": True}:
            return ProgramOutcome(status="completed", duration_s=duration)
        if "error" in message:
            return ProgramOutcome(status="raised", error=str(message["error"]), duration_s=duration)
        try:
            result = methods[message["method"]](*message["args"], **message["kwargs"])
            reply = {"result": result}
        except RobotCallError as exc:
            reply = {"error": str(exc), "status": exc.status}
        except Exception as exc:
            reply = {"error": str(exc), "kind": type(exc).__name__}
        if stopped.is_set():
            break
        process.stdin.write(
            json.dumps(reply, default=_wire_value, allow_nan=False).encode() + b"\n"
        )
        process.stdin.flush()
    return ProgramOutcome(
        status="raised",
        error="Candidate stopped before returning a result",
        duration_s=time.monotonic() - started,
    )


def _wire_value(value: Any) -> Any:
    if isinstance(value, Path):
        return str(value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return dataclasses.asdict(value)
    raise TypeError(f"unsupported robot API result: {type(value).__name__}")


def run_child(argv: Sequence[str]) -> None:
    """Trusted broker. The candidate receives only its source, task and robot API pipes."""
    program, run, task, factory = argv
    run_dir = Path(run)
    module_name, function_name = factory.split(":")
    make_backend: BackendFactory = getattr(importlib.import_module(module_name), function_name)
    backend = make_backend(run_dir)
    robot = Robot(backend, run_dir)
    if sys.stdin.buffer.read(1) != b"G":
        return
    outcome = _run_candidate(Path(program), task, robot, backend, sys.stdin.buffer)
    if outcome is not None:
        (run_dir / "outcome.json").write_text(outcome.model_dump_json(indent=2))


def _run_candidate(
    program: Path, task: str, robot: Robot, backend: RobotBackend, control: BinaryIO
) -> ProgramOutcome | None:
    """Run until the candidate finishes or the caller closes the control pipe."""
    stopped = threading.Event()
    command = [sys.executable, "-I", "-S", candidate.__file__]
    if sys.platform == "linux":
        command.append(os.environ.get("DIMOS_LIBSECCOMP", "libseccomp.so.2"))
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, env={}
    ) as process:
        with ThreadPoolExecutor(max_workers=1) as worker:
            ended, end = os.pipe()
            serving = worker.submit(_serve, process, robot, program, task, stopped)
            serving.add_done_callback(lambda _: os.close(end))
            try:
                # Wakes when the candidate ends too: its last command may still be running.
                if control in select.select([control, ended], [], [])[0]:
                    return None
                return serving.result()
            finally:
                os.close(ended)
                stopped.set()
                process.kill()
                process.wait()
                try:
                    # An RPC can be between planning and execution at the deadline.
                    # Stop it as soon as possible, then confirm again after it drains.
                    while not serving.done():
                        backend.cancel()
                        wait([serving], timeout=_STOP_POLL_S)
                finally:
                    wait([serving])
                    # The candidate may exit while the broker is flushing its last reply.
                    assert process.stdin is not None
                    with suppress(BrokenPipeError):
                        process.stdin.close()
                    try:
                        backend.cancel()
                    finally:
                        backend.restore()


def _stack_env(blueprint: str | None = None) -> dict[str, str]:
    """This process's environment on the domain of the stack running on this machine.

    The default domain follows the working directory, and an exported skill runs from its
    own folder, so an unset domain falls back to the one stack that is running.
    Exits when ``blueprint`` is given and that domain runs anything else.
    """
    adopt_workspace_pinned_domain(global_config)
    domain = global_config.domain_id
    runs = list_runs()
    if "domain_id" not in global_config.model_fields_set:
        running = {run.domain_id for run in runs if run.domain_id is not None}
        if running and domain not in running:
            if len(running) > 1:
                raise SystemExit(
                    f"several DimOS stacks are running, on domains {sorted(running)}: "
                    "set DIMOS_DOMAIN_ID to the one to use"
                )
            [domain] = running
    if blueprint is not None:
        found = sorted({run.blueprint for run in runs if run.domain_id == domain})
        if found != [blueprint]:
            raise SystemExit(
                f"this program is for the blueprint {blueprint!r}, but domain {domain!r} runs "
                f"{', '.join(found) or 'no stack'}. Nothing was moved. To run it on another "
                "stack, name that stack's blueprint with --blueprint"
            )
    env = dict(os.environ)
    set_domain_env(env, domain)
    return env


def main(argv: Sequence[str] | None = None) -> int:
    """Run a program once on the DimOS stack running on this machine and print
    how it ended and where its trace and keyframes are. Returns the exit code:
    0 when the program completed, 1 otherwise."""
    parser = argparse.ArgumentParser(
        prog="python -m dimos.manipulation.code_policy.runner",
        description="Run a program, run(robot, task), once on the running DimOS stack.",
    )
    parser.add_argument("program", type=Path, help="the program file")
    parser.add_argument("--task", required=True, help="the task in words, as task.text")
    parser.add_argument("--out", type=Path, help="trace and keyframe folder (default: a temp dir)")
    parser.add_argument(
        "--timeout", type=float, default=DEFAULT_TIMEOUT_S, help="seconds before a kill"
    )
    parser.add_argument("--blueprint", help="refuse to run on a stack of any other blueprint")
    args = parser.parse_args(argv)
    program: Path = args.program.resolve()
    validate_program(program.read_text())
    out: Path = args.out or Path(tempfile.mkdtemp(prefix=f"{program.stem}-"))
    env = _stack_env(args.blueprint)
    outcome = run_program(program, out, args.task, args.timeout, LIVE_BACKEND, env)
    print(f"outcome: {outcome.status} after {outcome.duration_s:.1f} s")
    if outcome.error:
        print(outcome.error)
    print(f"trace: {out / TRACE_NAME}")
    print(f"keyframes: {out / 'keyframes'}")
    return 0 if outcome.status == "completed" else 1


if __name__ == "__main__":
    sys.exit(main())
