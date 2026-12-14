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

"""What the live view follows besides streams: the agent's conversations (through the
gateway) and the robot API's episode events (``events.jsonl``)."""

from __future__ import annotations

from collections.abc import Callable, Sequence
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
from typing import Any

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

#: The gateway watcher: a Node script that prints the gateway's conversations as JSON lines.
WATCH_SCRIPT = Path(__file__).resolve().parents[2] / "frontends" / "watch" / "watch.ts"
#: Where this machine keeps Node.js when it is not on PATH (the agent needs 24 or 26).
LOCAL_NODE = Path.home() / ".local" / "opt" / "node" / "bin" / "node"

Emit = Callable[[dict[str, Any]], None]


def default_gateway_socket() -> Path:
    """The gateway socket a default ``dimos agent`` uses (``gateway/config/paths.ts``)."""
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    if runtime:
        return Path(runtime) / "dimos-agent.sock"
    state = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state"))
    return state / "dimos" / "agent" / "dimos-agent.sock"


def find_node() -> str | None:
    found = shutil.which("node")
    if found:
        return found
    return str(LOCAL_NODE) if LOCAL_NODE.exists() else None


class AgentWatch:
    """Runs the gateway watcher on the first of ``sockets`` that exists and hands each line
    it prints to ``emit``; restarts it when the gateway goes away or is not up yet.

    ``emit`` gets ``{"type": "status", "status": ...}`` for the watcher's own state
    (``connected``, ``waiting``, ``unavailable``) and the watcher's lines otherwise.
    """

    def __init__(self, sockets: Sequence[Path], emit: Emit, retry_s: float = 2.0) -> None:
        self.sockets = list(sockets)
        self._emit = emit
        self._retry_s = retry_s
        self._stop = threading.Event()
        self._process: subprocess.Popen[str] | None = None
        self._thread = threading.Thread(target=self._run, name="live-view-agent", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
        self._thread.join(timeout=3)

    def _status(self, status: str, detail: str = "") -> None:
        self._emit({"type": "status", "status": status, "detail": detail})

    def _run(self) -> None:
        node = find_node()
        if node is None or not WATCH_SCRIPT.exists():
            self._status("unavailable", "Node.js 24+ is needed to follow the agent")
            return
        while not self._stop.is_set():
            socket = next((s for s in self.sockets if s.exists()), None)
            if socket is None:
                self._status("waiting", "no gateway at " + ", ".join(map(str, self.sockets)))
                self._stop.wait(self._retry_s)
                continue
            self._process = subprocess.Popen(
                [node, str(WATCH_SCRIPT), "--socket", str(socket)],
                cwd=WATCH_SCRIPT.parents[2],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )
            self._status("connected", str(socket))
            assert self._process.stdout is not None
            for line in self._process.stdout:
                if self._stop.is_set():
                    break
                try:
                    self._emit(json.loads(line))
                except json.JSONDecodeError:
                    continue
            code = self._process.wait()
            if self._stop.is_set():
                return
            error = self._process.stderr.read()[-500:] if self._process.stderr else ""
            self._status("waiting", f"the gateway watcher stopped ({code}) {error}".strip())
            self._stop.wait(self._retry_s)


class EpisodeTail:
    """Follows the newest episode's ``events.jsonl`` under ``root`` (the robot API writes
    one folder per episode) and hands ``emit`` each event as it is appended.

    A newer episode folder replaces the one followed: ``emit`` gets
    ``{"type": "episode", "name": ..., "path": ...}`` first, then the new one's events.
    """

    def __init__(self, root: Path, emit: Emit, poll_s: float = 0.2) -> None:
        self.root = root
        self._emit = emit
        self._poll_s = poll_s
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="live-view-episodes", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=3)

    def newest(self) -> Path | None:
        """The most recently written episode's event log."""
        if not self.root.is_dir():
            return None
        logs = [d / "events.jsonl" for d in self.root.iterdir() if (d / "events.jsonl").is_file()]
        return max(logs, key=lambda p: p.stat().st_mtime, default=None)

    def _run(self) -> None:
        current: Path | None = None
        offset = 0
        partial = ""
        while not self._stop.is_set():
            newest = self.newest()
            if newest is not None and newest != current:
                current, offset, partial = newest, 0, ""
                self._emit({"type": "episode", "name": newest.parent.name, "path": str(newest)})
            if current is not None:
                try:
                    with current.open() as events:
                        events.seek(offset)
                        chunk = events.read()
                        offset = events.tell()
                except OSError:
                    chunk = ""
                lines = (partial + chunk).split("\n")
                partial = lines.pop()
                for line in lines:
                    if not line.strip():
                        continue
                    try:
                        record = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    self._emit({"type": "event", **record})
            self._stop.wait(self._poll_s)
