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

"""A persistent Python sandbox: a child process that runs an agent's cells one at a time.

The namespace persists between cells. It starts with ``show(image, label)``, which adds a
picture to the cell's reply, and ``app``, the running DimOS stack (``Dimos.connect()``, made on
first use). A setup function named ``"package.module:function"`` may add more: it gets the
:class:`Session` before the first cell, fills ``session.namespace`` and may register
``session.after_cell`` hooks, whose fields go in each reply's ``status``.

The child is a plain subprocess (:mod:`dimos.agents.cells.sandbox_child`), not a
``multiprocessing`` child: DimOS workers are daemonic processes, which ``multiprocessing`` does
not let start children. A crash or a runaway cell costs only the child: the host starts a new
one, and the namespace starts over.
"""

from __future__ import annotations

import ast
from collections.abc import Callable
from dataclasses import dataclass, field
import importlib
import linecache
from multiprocessing.connection import Connection
import os
import socket
import subprocess
import sys
import time
import traceback
from typing import Any

import numpy as np
from numpy.typing import ArrayLike, NDArray

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.porcelain.dimos import Dimos
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CELL_FILE = "<cell>"

#: A picture for the model: its label and JPEG bytes.
Picture = tuple[str, bytes]

#: Status fields a hook adds to each reply, or None.
AfterCell = Callable[[], "dict[str, Any] | None"]

_CHILD_MODULE = "dimos.agents.cells.sandbox_child"
_THREAD_VARS = ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS")
#: How long a child may take to exit once its connection closes, or to be reaped once killed.
_EXIT_WAIT_S = 5.0
#: How often a running cell's host checks that the child is still alive.
_ALIVE_CHECK_S = 1.0


@dataclass
class CellResult:
    output: str
    error: str | None
    seconds: float
    pictures: list[Picture] = field(default_factory=list)
    status: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class SandboxOptions:
    """How the sandbox starts and what it may use.

    Attributes:
        setup: ``"package.module:function"`` called with the :class:`Session` before the first
            cell, or None.
        conversation: The conversation the sandbox serves, for the setup function.
        cell_timeout_s: Longest one cell may run before the child is restarted.
        output_chars: Longest output a reply carries; the middle of a longer one is cut.
        memory_bytes: The child's address-space limit.
        threads: BLAS and OpenMP threads the child may start.
        jpeg_quality: Quality of the pictures ``show`` encodes.
        config: The host's ``GlobalConfig.model_dump()``, which the child adopts as a worker
            does, so ``app`` finds the host's stack.
    """

    setup: str | None = None
    conversation: int | None = None
    cell_timeout_s: float = 900.0
    output_chars: int = 12_000
    memory_bytes: int = 16 << 30
    threads: int = 4
    jpeg_quality: int = 90
    config: dict[str, Any] = field(default_factory=dict)


def _picture_array(array: NDArray[Any]) -> NDArray[Any]:
    """An HxW or HxWx3 uint8 array: alpha dropped, floats in [0, 1] scaled, others clipped."""
    if array.ndim == 3 and array.shape[2] == 1:
        array = array[:, :, 0]
    if array.ndim not in (2, 3) or (array.ndim == 3 and array.shape[2] not in (3, 4)):
        raise ValueError(f"show() needs an HxW, HxWx3 or HxWx4 image, got shape {array.shape}")
    if array.ndim == 3:
        array = array[:, :, :3]
    if array.dtype != np.uint8:
        values = array.astype(np.float64)
        if values.size and np.issubdtype(array.dtype, np.floating) and values.max() <= 1.0:
            values = values * 255.0
        array = np.clip(values, 0, 255).astype(np.uint8)
    return array


def encode_picture(image: Image | ArrayLike, quality: int = 90) -> bytes:
    """JPEG bytes of an RGB, RGBA or grayscale array, or of an ``Image``.

    Float arrays with values in [0, 1] are scaled to [0, 255]; others are clipped.
    """
    array = _picture_array(
        image.to_rgb().as_numpy() if isinstance(image, Image) else np.asarray(image)
    )
    pixels = ImageFormat.GRAY if array.ndim == 2 else ImageFormat.RGB
    return Image.from_numpy(array, format=pixels).to_jpeg_bytes(quality)


class Session:
    """The sandbox as a setup function sees it, in the child process."""

    def __init__(self, conversation: int | None, jpeg_quality: int = 90) -> None:
        self.conversation = conversation
        self.namespace: dict[str, Any] = {"__name__": "__cell__"}
        self._quality = jpeg_quality
        self._pictures: list[Picture] = []
        self._hooks: list[AfterCell] = []
        self._app: Dimos | None = None
        self.namespace["show"] = self.show
        self.namespace["app"] = _LazyApp(self)

    @property
    def app(self) -> Dimos:
        """The running stack, connected on first use."""
        if self._app is None:
            self._app = Dimos.connect()
        return self._app

    def show(self, image: Image | ArrayLike, label: str | None = None) -> None:
        """Add a picture to this cell's reply: an RGB (or RGBA, grayscale) array, or an Image."""
        data = encode_picture(image, self._quality)
        self._pictures.append((label or f"picture {len(self._pictures) + 1}", data))

    def after_cell(self, hook: AfterCell) -> None:
        """Run ``hook`` after each cell; the fields it returns go in the reply's ``status``."""
        self._hooks.append(hook)

    def end_cell(self) -> tuple[list[Picture], dict[str, Any]]:
        """Runs the hooks and takes the cell's pictures."""
        status: dict[str, Any] = {}
        for hook in self._hooks:
            try:
                status.update(hook() or {})
            except Exception as error:
                status["after_cell_error"] = f"{type(error).__name__}: {error}"
        pictures, self._pictures = self._pictures, []
        return pictures, status

    def close(self) -> None:
        if self._app is not None:
            self._app.stop()
            self._app = None


class _LazyApp:
    """``app`` in the namespace: the stack, connected when a cell first uses it."""

    def __init__(self, session: Session) -> None:
        self._session = session

    def __getattr__(self, name: str) -> Any:
        return getattr(self._session.app, name)

    def __dir__(self) -> list[str]:
        return dir(self._session.app)

    def __repr__(self) -> str:
        return "<app: the running DimOS stack>"


def load_setup(path: str) -> Callable[[Session], None]:
    """The function a ``"package.module:function"`` path names."""
    module_name, _, name = path.partition(":")
    if not module_name or not name:
        raise ValueError(f"a setup path is 'package.module:function', not {path!r}")
    function: Callable[[Session], None] = getattr(importlib.import_module(module_name), name)
    return function


def run_cell(code: str, namespace: dict[str, Any]) -> None:
    """Runs ``code`` in ``namespace`` and prints the repr of a final expression's value."""
    linecache.cache[CELL_FILE] = (len(code), None, code.splitlines(True), CELL_FILE)
    tree = ast.parse(code, CELL_FILE, "exec")
    last = None
    if tree.body and isinstance(tree.body[-1], ast.Expr):
        final = tree.body.pop()
        assert isinstance(final, ast.Expr)
        last = ast.Expression(final.value)
    exec(compile(tree, CELL_FILE, "exec"), namespace)
    if last is not None:
        value = eval(compile(last, CELL_FILE, "eval"), namespace)
        if value is not None:
            print(repr(value))


def format_error(error: BaseException) -> str:
    """The cell's own frames (the last three) and the exception, with its ``details`` if any."""
    frames = [f for f in traceback.extract_tb(error.__traceback__) if f.filename == CELL_FILE]
    lines = [f"line {f.lineno}: {f.line}" for f in frames[-3:]]
    head = f"{type(error).__name__}: {error}"
    details = getattr(error, "details", None)
    if details:
        head += f"\ndetails: {details}"
    return "\n".join([*lines, head]) if lines else head


def truncate(text: str, limit: int) -> str:
    if len(text) <= limit:
        return text
    head = text[: limit // 2]
    tail = text[-limit // 2 :]
    return f"{head}\n... [{len(text) - limit} characters cut] ...\n{tail}"


class Sandbox:
    """One persistent namespace in a child process; ``run`` runs a cell and waits for it."""

    def __init__(self, options: SandboxOptions) -> None:
        self.options = options
        self._process: subprocess.Popen[bytes] | None = None
        self._connection: Connection | None = None

    def start(self) -> None:
        parent, child = socket.socketpair()
        # On a many-core host, BLAS and OpenMP start a thread (and reserve memory) per core,
        # which exhausts the address-space limit.
        env = {**os.environ, **dict.fromkeys(_THREAD_VARS, str(self.options.threads))}
        with child:
            self._process = subprocess.Popen(
                [sys.executable, "-m", _CHILD_MODULE, str(child.fileno())],
                pass_fds=(child.fileno(),),
                env=env,
            )
        self._connection = Connection(parent.detach())
        self._connection.send(self.options)

    def close(self) -> None:
        """Closes the connection, which tells the child to exit, and waits for it."""
        connection, process = self._connection, self._process
        self._connection = None
        self._process = None
        if connection is not None:
            connection.close()
        if process is None:
            return
        try:
            process.wait(timeout=_EXIT_WAIT_S)
        except subprocess.TimeoutExpired:
            logger.warning("A cell sandbox did not exit; killing it", pid=process.pid)
            process.kill()
            process.wait(timeout=_EXIT_WAIT_S)

    def _restart(self) -> None:
        if self._process is not None:
            self._process.kill()
        self.close()
        self.start()

    def run(self, code: str) -> CellResult:
        if self._connection is None:
            self.start()
        assert self._connection is not None and self._process is not None
        started = time.monotonic()
        timeout_s = self.options.cell_timeout_s
        try:
            self._connection.send(code)
            while True:
                remaining = timeout_s - (time.monotonic() - started)
                if remaining <= 0:
                    self._restart()
                    return CellResult(
                        "",
                        f"the cell ran longer than {timeout_s:.0f} s and was stopped; "
                        "the Python namespace was reset",
                        time.monotonic() - started,
                    )
                if self._connection.poll(min(remaining, _ALIVE_CHECK_S)):
                    message = self._connection.recv()
                    break
                if self._process.poll() is not None:
                    raise EOFError
        except (EOFError, OSError):
            self._restart()
            return CellResult(
                "",
                "the Python sandbox crashed (out of memory?); the namespace was reset",
                time.monotonic() - started,
            )
        return CellResult(
            truncate(message["output"], self.options.output_chars),
            message["error"],
            time.monotonic() - started,
            pictures=list(message["pictures"]),
            status=dict(message["status"]),
        )
