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

"""Python cells for agents: the ``python`` and ``python_wait`` skills.

Each conversation (:func:`~dimos.agents.annotation.current_conversation`; calls without one
share a session) gets its own :class:`~dimos.agents.cells.sandbox.Sandbox`, started on its first
cell. Cells run one at a time per conversation.

A cell may run for minutes, but McpServer's call to a skill is an RPC that fails after
``DEFAULT_RPC_TIMEOUT``. So a call that is not done after ``poll_s`` answers "cell N is still
running" with the metadata ``{"state": "running", "cell": N}``, and the caller asks
``python_wait(N)``, which waits up to ``poll_s`` again. The existing long-call mechanisms do not
fit: ``ToolStream`` pushes text notifications that no caller can match to its call and that
carry no pictures (the agent harness ignores them), and the harness's ``run_in_background``
moves a call it is still awaiting, which must return within the RPC timeout all the same.

A reply is one JSON text, ``{output, error?, pictures?, status}``, then each picture the cell
showed. ``status`` holds the setup's ``after_cell`` fields and ``seconds``.
"""

from __future__ import annotations

import base64
from collections import OrderedDict
from dataclasses import dataclass, field
import json
from pathlib import Path
import queue
import re
import threading
import time
from typing import Any, Literal

from pydantic import model_validator

from dimos.agents.annotation import current_conversation, skill
from dimos.agents.cells.sandbox import CellResult, Picture, Sandbox, SandboxOptions
from dimos.agents.mcp.content import image_url
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUT
from dimos.utils.logging_config import setup_logger
from dimos.utils.sequential_ids import SequentialIds

logger = setup_logger()

CellState = Literal["done", "running"]

#: How long a finished cell's reply waits for ``python_wait`` before it is dropped.
UNCOLLECTED_KEEP_S = 600.0
#: How long stopping waits for a session to close its sandbox.
_CLOSE_WAIT_S = 10.0


@dataclass
class CellReply(SkillResult):
    """A ``python``/``python_wait`` reply: the response text, then each picture.

    ``metadata`` is ``{"state": "done"}`` or ``{"state": "running", "cell": N}``.

    Attributes:
        pictures: The pictures the cell showed, as (label, JPEG bytes), in order.
    """

    pictures: list[Picture] = field(default_factory=list)

    def agent_encode(self) -> list[dict[str, Any]]:
        """The text, then each picture as an ``image_url`` block, as ``Image.agent_encode`` gives."""
        return [
            {"type": "text", "text": self.message},
            *(
                image_url(base64.b64encode(jpeg).decode(), "image/jpeg")
                for _, jpeg in self.pictures
            ),
        ]


def cell_response(result: CellResult) -> dict[str, Any]:
    """A cell's reply text as the model reads it: output, error, picture labels, status."""
    response: dict[str, Any] = {"output": result.output}
    if result.error:
        response["error"] = result.error
    if result.pictures:
        response["pictures"] = [label for label, _ in result.pictures]
    response["status"] = {**result.status, "seconds": round(result.seconds, 1)}
    return response


def _reply(text: str, state: CellState = "done", cell: int | None = None) -> CellReply:
    metadata: dict[str, Any] = {"state": state}
    if cell is not None:
        metadata["cell"] = cell
    return CellReply(message=text, metadata=metadata)


class CellLog:
    """A session's ``cells.jsonl`` and its pictures, under ``images/``."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        (folder / "images").mkdir(parents=True, exist_ok=True)
        self._pictures = len(list((folder / "images").iterdir()))

    def log(self, cell: int, code: str, response: dict[str, Any], pictures: list[Picture]) -> None:
        files = []
        for label, data in pictures:
            self._pictures += 1
            name = f"{self._pictures:04d}_{re.sub(r'[^A-Za-z0-9_.-]+', '_', label)[:60]}.jpg"
            (self.folder / "images" / name).write_bytes(data)
            files.append(name)
        record = {"t": time.time(), "cell": cell, "code": code, "response": response}
        if files:
            record["images"] = files
        with (self.folder / "cells.jsonl").open("a") as stream:
            stream.write(json.dumps(record, default=str) + "\n")


@dataclass
class _Cell:
    id: int
    code: str
    done: threading.Event = field(default_factory=threading.Event)
    reply: CellReply | None = None
    #: ``time.monotonic()`` when the reply was set, just before ``done``.
    finished: float | None = None

    def uncollected(self, now: float) -> bool:
        """Whether the cell finished more than ``UNCOLLECTED_KEEP_S`` before ``now``."""
        return self.done.is_set() and now - (self.finished or now) > UNCOLLECTED_KEEP_S


class _Session:
    """One conversation's sandbox and the thread that runs its cells in order."""

    def __init__(self, sandbox: Sandbox, log: CellLog | None) -> None:
        self.sandbox = sandbox
        self.log = log
        self._cells: queue.Queue[_Cell | None] = queue.Queue()
        self._pending = 0
        self._pending_lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, name="cells-session", daemon=True)

    def start(self) -> None:
        self._thread.start()

    @property
    def closed(self) -> bool:
        return not self._thread.is_alive()

    @property
    def busy(self) -> bool:
        with self._pending_lock:
            return self._pending > 0

    def submit(self, cell: _Cell) -> None:
        with self._pending_lock:
            self._pending += 1
        self._cells.put(cell)

    def _run(self) -> None:
        try:
            while (cell := self._cells.get()) is not None:
                try:
                    result = self.sandbox.run(cell.code)
                    response = cell_response(result)
                    if self.log is not None:
                        self.log.log(cell.id, cell.code, response, result.pictures)
                    cell.reply = CellReply(
                        message=json.dumps(response, default=str),
                        metadata={"state": "done"},
                        pictures=result.pictures,
                    )
                except Exception as error:
                    logger.exception("A cell failed in the host")
                    cell.reply = _reply(json.dumps({"error": f"{type(error).__name__}: {error}"}))
                finally:
                    cell.finished = time.monotonic()
                    with self._pending_lock:
                        self._pending -= 1
                    cell.done.set()
        finally:
            self.sandbox.close()

    def request_close(self) -> None:
        """Closes the sandbox once the cells already submitted have run, without waiting."""
        self._cells.put(None)

    def join(self, timeout_s: float) -> None:
        self._thread.join(timeout=timeout_s)
        if self._thread.is_alive():
            logger.warning("A cell session was still running a cell when the module stopped")


class CellsConfig(ModuleConfig):
    """Where cells run and how long they may take.

    Attributes:
        setup: ``"package.module:function"`` that fills each sandbox's namespace (see
            :mod:`dimos.agents.cells.sandbox`), or None for ``show`` and ``app`` only.
        poll_s: Longest one ``python``/``python_wait`` call blocks; must be below
            ``DEFAULT_RPC_TIMEOUT``, McpServer's timeout for a skill call.
        cell_timeout_s: Longest one cell may run before its sandbox is restarted.
        output_chars: Longest output a reply carries.
        memory_bytes: Each sandbox's address-space limit.
        threads: BLAS and OpenMP threads a sandbox may start.
        jpeg_quality: Quality of the pictures ``show`` encodes.
        max_sessions: Sandboxes kept at once; the least recently used idle one closes first.
        log_dir: Where each conversation's ``conversation-<id>/cells.jsonl`` and pictures go,
            or None for no log.
    """

    setup: str | None = None
    poll_s: float = 50.0
    cell_timeout_s: float = 900.0
    output_chars: int = 12_000
    memory_bytes: int = 16 << 30
    threads: int = 4
    jpeg_quality: int = 90
    max_sessions: int = 4
    log_dir: str | None = None

    @model_validator(mode="after")
    def _poll_within_rpc_timeout(self) -> CellsConfig:
        if not 0 < self.poll_s < DEFAULT_RPC_TIMEOUT:
            raise ValueError(
                f"poll_s must be above 0 and below the {DEFAULT_RPC_TIMEOUT:.0f} s RPC timeout, "
                f"not {self.poll_s}"
            )
        return self


class CellsModule(Module):
    """Runs agents' Python cells, one persistent sandbox per conversation."""

    config: CellsConfig

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sessions: OrderedDict[int | None, _Session] = OrderedDict()
        self._closing: list[_Session] = []
        self._cells: dict[int, _Cell] = {}
        self._lock = threading.Lock()
        self._ids = SequentialIds()

    @rpc
    def stop(self) -> None:
        with self._lock:
            sessions = [*self._sessions.values(), *self._closing]
            self._sessions.clear()
            self._closing.clear()
        for session in sessions:
            session.request_close()
        for session in sessions:
            session.join(_CLOSE_WAIT_S)
        super().stop()

    def _options(self, conversation: int | None) -> SandboxOptions:
        return SandboxOptions(
            setup=self.config.setup,
            conversation=conversation,
            cell_timeout_s=self.config.cell_timeout_s,
            output_chars=self.config.output_chars,
            memory_bytes=self.config.memory_bytes,
            threads=self.config.threads,
            jpeg_quality=self.config.jpeg_quality,
            config=self.config.g.model_dump(),
        )

    def _submit(self, conversation: int | None, cell: _Cell) -> None:
        """Queues ``cell`` in the conversation's session, started if new.

        Also closes the least recently used idle sessions past ``max_sessions`` and drops
        finished cells nobody collected. All under the lock, so no session closes between
        being chosen and receiving the cell.
        """
        now = time.monotonic()
        with self._lock:
            for id_ in [id_ for id_, old in self._cells.items() if old.uncollected(now)]:
                del self._cells[id_]
            self._cells[cell.id] = cell
            self._closing = [old for old in self._closing if not old.closed]
            session = self._sessions.get(conversation)
            if session is None:
                log = None
                if self.config.log_dir is not None:
                    name = "shared" if conversation is None else f"conversation-{conversation}"
                    log = CellLog(Path(self.config.log_dir) / name)
                session = _Session(Sandbox(self._options(conversation)), log)
                session.start()
                self._sessions[conversation] = session
            self._sessions.move_to_end(conversation)
            session.submit(cell)
            idle = [key for key, old in self._sessions.items() if not old.busy]
            for key in idle[: max(0, len(self._sessions) - self.config.max_sessions)]:
                old = self._sessions.pop(key)
                old.request_close()
                self._closing.append(old)

    def _wait_for(self, cell: _Cell) -> CellReply:
        if cell.done.wait(self.config.poll_s) and cell.reply is not None:
            with self._lock:
                self._cells.pop(cell.id, None)
            return cell.reply
        return _reply(f"cell {cell.id} is still running", "running", cell.id)

    @skill
    def python(self, code: str) -> CellReply:
        """Run a Python cell in your persistent session (variables persist between cells). `show(image, label)` adds a picture (an RGB array or an Image) to the reply, and `app` is the running DimOS stack. Printed output, the value of the last expression, errors, and the pictures shown are returned. A cell still running after a while is reported with its number; call `python_wait` with it.

        Args:
            code: Python source of the cell.
        """
        # Numbered from 1: the harness reads the number back as a positive cell.
        cell = _Cell(self._ids.next() + 1, code)
        self._submit(current_conversation(), cell)
        return self._wait_for(cell)

    @skill
    def python_wait(self, cell: int) -> CellReply:
        """Wait for a cell that `python` reported as still running, and return its result.

        Args:
            cell: The cell number `python` returned.
        """
        with self._lock:
            found = self._cells.get(cell)
        if found is None:
            return _reply(json.dumps({"error": f"no running cell {cell}"}))
        return self._wait_for(found)
