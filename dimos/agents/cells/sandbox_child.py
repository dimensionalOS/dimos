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

"""The sandbox's child process: ``python -m dimos.agents.cells.sandbox_child <fd>``.

:class:`~dimos.agents.cells.sandbox.Sandbox` starts it with one end of a socket pair as ``fd``,
then sends the :class:`~dimos.agents.cells.sandbox.SandboxOptions`, then each cell's code. The
child answers each cell with its output, error, pictures and status, and exits when the host
closes the connection.
"""

from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
import io
from multiprocessing.connection import Connection
import resource
import sys

from dimos.agents.cells.sandbox import (
    SandboxOptions,
    Session,
    format_error,
    load_setup,
    run_cell,
)
from dimos.core.global_config import global_config
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def _limit_memory(limit: int) -> None:
    try:
        resource.setrlimit(resource.RLIMIT_AS, (limit, limit))
    except (ValueError, OSError):
        logger.warning("The cell sandbox runs without a memory limit", limit=limit, exc_info=True)


def _join(first: str | None, second: str) -> str:
    return second if first is None else f"{first}\n{second}"


def serve(connection: Connection) -> None:
    """Runs cells sent on ``connection`` until the host closes it."""
    options = connection.recv()
    assert isinstance(options, SandboxOptions), f"expected SandboxOptions, got {options!r}"
    _limit_memory(options.memory_bytes)
    global_config.update(**options.config)
    session = Session(options.conversation, options.jpeg_quality)
    setup_error = None
    if options.setup:
        try:
            load_setup(options.setup)(session)
        except Exception as error:
            setup_error = f"the sandbox setup {options.setup} failed: {format_error(error)}"
    try:
        while True:
            try:
                code = connection.recv()
            except EOFError:
                return
            buffer = io.StringIO()
            failure, setup_error = setup_error, None
            with redirect_stdout(buffer), redirect_stderr(buffer):
                try:
                    run_cell(code, session.namespace)
                except SyntaxError as exc:
                    failure = _join(failure, f"SyntaxError: {exc.msg} (line {exc.lineno})")
                except BaseException as exc:
                    failure = _join(failure, format_error(exc))
                pictures, status = session.end_cell()
            connection.send(
                {
                    "output": buffer.getvalue(),
                    "error": failure,
                    "pictures": pictures,
                    "status": status,
                }
            )
    finally:
        session.close()


if __name__ == "__main__":
    serve(Connection(int(sys.argv[1])))
