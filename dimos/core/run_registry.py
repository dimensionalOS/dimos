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

"""Run registry for tracking DimOS daemon processes."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field, fields
import json
import os
from pathlib import Path
import re
import secrets
import signal
import time
from typing import Any

from filelock import FileLock

from dimos.constants import RUN_SHUTDOWN_TIMEOUT, STATE_DIR
from dimos.core.config_secrets import SECRET_CONFIG_FIELDS, config_field_name, without_secret_values
from dimos.core.coordination.process_lifecycle import (
    is_pid_alive as is_pid_alive,
    kill_run_processes,
)
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

REGISTRY_DIR = STATE_DIR / "runs"


def registry_lock() -> FileLock:
    """Held from the read of an entry to the save of its change, so no other process's change is lost."""
    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    # not *.json, so list_runs never reads it
    return FileLock(REGISTRY_DIR / "registry.lock")


def _without_secret_options(argv: list[str]) -> list[str]:
    safe: list[str] = []
    skip_value = False
    for arg in argv:
        if skip_value:
            skip_value = False
            continue
        option, separator, _value = arg.partition("=")
        if option.startswith("--") and config_field_name(option) in SECRET_CONFIG_FIELDS:
            skip_value = separator == ""
            continue
        safe.append(arg)
    return safe


@dataclass
class RecorderEntry:
    """A recorder process writing one file of a run."""

    pid: int
    path: str
    log: str


@dataclass
class RunZenoh:
    """Where a run's streams are on zenoh, and the session settings that reach them."""

    key_prefix: str
    session: dict[str, object]


def _known_fields(cls: type, data: dict[str, Any]) -> dict[str, Any]:
    """``data`` without the keys ``cls`` does not know, which a newer dimos version may have added."""
    valid = {f.name for f in fields(cls)}
    return {key: value for key, value in data.items() if key in valid}


@dataclass
class RunEntry:
    """Metadata for a single DimOS run (daemon or foreground)."""

    run_id: str
    pid: int
    blueprint: str
    started_at: str
    log_dir: str
    cli_args: list[str] = field(default_factory=list)
    config_overrides: dict[str, object] = field(default_factory=dict)
    original_argv: list[str] = field(default_factory=list)
    mcp_url: str | None = None
    # None for a run on another transport.
    zenoh: RunZenoh | None = None
    recorders: list[RecorderEntry] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.config_overrides = without_secret_values(self.config_overrides)
        self.original_argv = _without_secret_options(self.original_argv)

    @property
    def registry_path(self) -> Path:
        return REGISTRY_DIR / f"{self.run_id}.json"

    def save(self) -> None:
        """Persist this entry to disk, atomically: list_runs deletes an entry it can't parse, so it mustn't see one half written."""
        REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
        # not *.json, so list_runs never reads it
        partial = self.registry_path.with_name(f"{self.registry_path.name}.{os.getpid()}.tmp")
        partial.write_text(json.dumps(asdict(self), indent=2))
        partial.replace(self.registry_path)

    def remove(self) -> None:
        """Delete this entry from disk."""
        self.registry_path.unlink(missing_ok=True)

    def unregister(self) -> list[RecorderEntry]:
        """Delete this entry from disk. Returns its recorders, with the ones other processes saved in it."""
        with registry_lock():
            try:
                recorders = RunEntry.load(self.registry_path).recorders
            except FileNotFoundError:
                # Never saved: the run ended before it was ready.
                recorders = self.recorders
            self.remove()
        return recorders

    @classmethod
    def load(cls, path: Path) -> RunEntry:
        """Load a RunEntry from a JSON file. Unknown keys are dropped so
        registry files written by older dimos versions still load.
        """
        data = json.loads(path.read_text())
        valid = {f.name for f in fields(cls)}
        known = {k: v for k, v in data.items() if k in valid}
        if known.get("zenoh") is not None:
            known["zenoh"] = RunZenoh(**_known_fields(RunZenoh, known["zenoh"]))
        known["recorders"] = [
            RecorderEntry(**_known_fields(RecorderEntry, recorder))
            for recorder in known.get("recorders", [])
        ]
        return cls(**known)


def generate_run_id(blueprint: str) -> str:
    """Generate a human-readable run ID: ``<stamp>-<4 hex>-<blueprint>``.

    The token keeps parallel runs of one blueprint, started in the same second,
    out of each other's recording and log folders.
    """
    ts = time.strftime("%Y%m%d-%H%M%S")
    safe_name = re.sub(r"[^a-zA-Z0-9_-]", "-", blueprint)
    return f"{ts}-{secrets.token_hex(2)}-{safe_name}"


def blueprint_from_run_id(run_id: str) -> str | None:
    """The blueprint name in a run ID, or None if it is not one.

    Also reads IDs from before the token, ``<stamp>-<blueprint>``.
    """
    m = re.fullmatch(r"\d{8}-\d{6}-(?:[0-9a-f]{4}-)?(.+)", run_id)
    return m.group(1) if m else None


def list_runs(alive_only: bool = True) -> list[RunEntry]:
    """List all registered runs, optionally filtering to alive processes."""
    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    entries: list[RunEntry] = []
    for f in sorted(REGISTRY_DIR.glob("*.json")):
        try:
            entry = RunEntry.load(f)
        except Exception:
            logger.warning("Corrupt registry entry, removing", path=str(f))
            f.unlink()
            continue

        if alive_only and not is_pid_alive(entry.pid):
            logger.info("Cleaning stale run entry", run_id=entry.run_id, pid=entry.pid)
            entry.remove()
            continue
        entries.append(entry)
    return entries


def cleanup_stale() -> int:
    """Remove registry entries for dead processes. Returns count removed.

    Before removing each stale entry, sweeps any descendants that outlived their
    main process (e.g., because main was SIGKILL'd and the watchdog also died).
    Sweep runs strictly on entries whose main PID is dead. A live run is never
    swept, so concurrent `dimos run` invocations are safe.
    """

    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    removed = 0
    for f in list(REGISTRY_DIR.glob("*.json")):
        try:
            entry = RunEntry.load(f)
            if not is_pid_alive(entry.pid):
                try:
                    killed = kill_run_processes(entry.run_id)
                    if killed:
                        logger.info(
                            "Swept descendants of stale run",
                            run_id=entry.run_id,
                            pid=entry.pid,
                            killed=killed,
                        )
                except Exception:
                    logger.error("Error sweeping stale run", run_id=entry.run_id, exc_info=True)
                entry.remove()
                removed += 1
        except Exception:
            f.unlink()
            removed += 1
    return removed


def get_most_recent(alive_only: bool = True) -> RunEntry | None:
    """Return the most recently created run entry, or None."""
    runs = list_runs(alive_only=alive_only)
    return runs[-1] if runs else None


def stop_entry(entry: RunEntry, force: bool = False) -> tuple[str, bool]:
    """Stop a DimOS instance by registry entry.

    Returns (message, success) for the CLI to display.
    """
    sig = signal.SIGKILL if force else signal.SIGTERM
    sig_name = "SIGKILL" if force else "SIGTERM"

    try:
        os.kill(entry.pid, sig)
    except ProcessLookupError:
        entry.remove()
        return ("Process already dead, cleaning registry", True)

    if not force:
        deadline = time.monotonic() + RUN_SHUTDOWN_TIMEOUT
        while is_pid_alive(entry.pid):
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(0.1, remaining))
                continue

            try:
                os.kill(entry.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            else:
                for _ in range(20):
                    if not is_pid_alive(entry.pid):
                        break
                    time.sleep(0.1)
            entry.remove()
            return (f"Escalated to SIGKILL after {sig_name} timeout", True)

    entry.remove()
    return (f"Stopped with {sig_name}", True)
