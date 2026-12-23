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
from datetime import datetime
import enum
import json
import os
from pathlib import Path
import re
import secrets
import signal
import time
from typing import TYPE_CHECKING

import psutil

from dimos.constants import RUN_SHUTDOWN_TIMEOUT, STATE_DIR
from dimos.core.config_secrets import SECRET_CONFIG_FIELDS, config_field_name, without_secret_values
from dimos.core.coordination.process_lifecycle import (
    is_pid_alive as is_pid_alive,
    kill_run_processes,
    process_identity,
)
from dimos.core.domain_id import default_domain_id, resolve_workspace_dir
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.global_config import GlobalConfig

logger = setup_logger()

REGISTRY_DIR = STATE_DIR / "runs"

# How much later than its entry a process may seem to have started. psutil computes the
# start time from the boot time, which moves a little whenever the clock is adjusted.
_START_TIME_SLACK_S = 1.0


class ProcessState(enum.Enum):
    """What is known about the process that a run entry names."""

    RUNNING = "running"
    # No process has the PID, or one that is proven not to be the run.
    GONE = "gone"
    # A process has the PID, and nothing proves that it is the run. Never signalled, never swept.
    UNVERIFIED = "unverified"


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
    domain_id: str | None = None
    cwd: str | None = None
    domain_pinned_by_blueprint: bool = False
    # process_identity() of pid. None in an entry written before the field existed.
    pid_identity: str | None = None

    def __post_init__(self) -> None:
        self.config_overrides = without_secret_values(self.config_overrides)
        self.original_argv = _without_secret_options(self.original_argv)
        # Older entries recorded the domain only in config_overrides.
        if self.domain_id is None:
            for key in ("domain_id", "zenoh_domain"):
                value = self.config_overrides.get(key)
                if isinstance(value, str):
                    self.domain_id = value
                    break

    @property
    def has_automatic_domain(self) -> bool:
        """Hosted runs use their run ID. Some blueprints select the empty domain."""
        return self.domain_id == self.run_id or (
            self.domain_pinned_by_blueprint and self.domain_id == ""
        )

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

    def process_state(self) -> ProcessState:
        """Whether the process that this entry was written for is running.

        After a reboot the PID can belong to another process, which is not the run.
        """
        if not is_pid_alive(self.pid):
            return ProcessState.GONE
        if self.pid_identity is None:
            # An entry of an older version, or of a run that could not read its identity.
            if self._process_is_older():
                return ProcessState.RUNNING
            return ProcessState.UNVERIFIED
        identity = process_identity(self.pid)
        if identity == self.pid_identity:
            return ProcessState.RUNNING
        if identity is not None:
            return ProcessState.GONE
        # Not read: the process ended just now, or the system does not show it.
        return ProcessState.UNVERIFIED if is_pid_alive(self.pid) else ProcessState.GONE

    def is_alive(self) -> bool:
        """False only when the run is known to be gone."""
        return self.process_state() is not ProcessState.GONE

    def _process_is_older(self) -> bool:
        """Whether the process started before this entry was made, as the process of the run did.

        Compares wall-clock times, so a clock that was stepped since then gives a wrong answer.
        """
        try:
            registered = datetime.fromisoformat(self.started_at).timestamp()
            started: float = psutil.Process(self.pid).create_time()
            return started <= registered + _START_TIME_SLACK_S
        except (TypeError, ValueError, psutil.Error):
            return False

    @classmethod
    def load(cls, path: Path) -> RunEntry:
        """Load a RunEntry from a JSON file. Unknown keys are dropped so
        registry files written by older dimos versions still load.
        """
        data = json.loads(path.read_text())
        valid = {entry_field.name for entry_field in fields(cls)}
        entry = cls(**{key: value for key, value in data.items() if key in valid})
        if type(entry.pid) is not int or entry.pid <= 0:
            raise ValueError(f"Not a PID: {entry.pid!r}")
        if entry.pid_identity is not None and not isinstance(entry.pid_identity, str):
            raise ValueError(f"Not a process identity: {entry.pid_identity!r}")
        return entry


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


def _matches_domain(
    entry: RunEntry,
    domain_id: str | None,
    *,
    include_legacy: bool = False,
) -> bool:
    """Match *entry* to *domain_id*.

    Pre-upgrade entries without a recorded domain ran in the unscoped default
    namespace (``""``), so they match ``""`` or an implicit default lookup when
    *include_legacy* is True, never an explicitly named domain.
    """
    if domain_id is None:
        return True
    if entry.domain_id is None:
        return include_legacy or domain_id == ""
    return entry.domain_id == domain_id


def _in_workspace(path: str | Path, workspace: Path) -> bool:
    try:
        return resolve_workspace_dir(path) == workspace
    except OSError:
        return False


def narrow_to_workspace(
    runs: list[RunEntry],
    *,
    cwd: str | Path | None = None,
) -> list[RunEntry]:
    """When *runs* includes entries from the caller's workspace, return only those."""
    if len(runs) <= 1:
        return runs
    try:
        current_ws = resolve_workspace_dir(cwd)
    except OSError:
        return runs
    same_ws = [run for run in runs if run.cwd and _in_workspace(run.cwd, current_ws)]
    return same_ws or runs


def select_run(
    runs: list[RunEntry],
    *,
    domain_id: str | None = None,
    cwd: str | Path | None = None,
) -> RunEntry | None:
    """Pick the most recent matching run, breaking filtered same-domain ties by workspace."""
    if not runs:
        return None
    candidates = runs
    if domain_id is not None:
        exact = [run for run in runs if run.domain_id == domain_id]
        if exact:
            candidates = exact
        candidates = narrow_to_workspace(candidates, cwd=cwd)
    return candidates[-1]


def list_runs(
    alive_only: bool = True,
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> list[RunEntry]:
    """List registered runs, optionally filtering to alive processes and/or *domain_id*.

    Removes nothing. The entry of a dead run stays until cleanup_stale() has
    killed what the run left behind. A run whose process cannot be verified
    counts as alive.
    """
    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    entries: list[RunEntry] = []
    for registry_path in sorted(REGISTRY_DIR.glob("*.json")):
        try:
            entry = RunEntry.load(registry_path)
        except Exception:
            # Gone, or corrupt. cleanup_stale() removes a corrupt one.
            continue

        if alive_only and not entry.is_alive():
            continue
        if _matches_domain(entry, domain_id, include_legacy=include_legacy):
            entries.append(entry)
    return entries


def _remove_dead(entry: RunEntry) -> None:
    """Remove the entry of a dead run, after killing the processes that outlived it.

    Only for an entry whose main process is dead. A live run is never swept, so
    concurrent `dimos run` invocations are safe.
    """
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


def cleanup_stale() -> int:
    """Remove registry entries for dead processes. Returns count removed.

    Before removing each stale entry, sweeps any descendants that outlived their
    main process (e.g., because main was SIGKILL'd and the watchdog also died).
    An entry whose process cannot be verified is kept, and its run is not swept.
    """

    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    removed = 0
    for registry_path in list(REGISTRY_DIR.glob("*.json")):
        try:
            entry = RunEntry.load(registry_path)
        except FileNotFoundError:
            continue
        except Exception:
            # Not swept: nothing says that its run is dead.
            logger.warning("Corrupt registry entry, removing", path=str(registry_path))
            registry_path.unlink(missing_ok=True)
            removed += 1
            continue
        if not entry.is_alive():
            _remove_dead(entry)
            removed += 1
    return removed


def get_most_recent(
    alive_only: bool = True,
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> RunEntry | None:
    """Return the most recently created run entry (optionally scoped to *domain_id*).

    When *domain_id* is given, prefers an exact domain match over legacy entries
    and breaks ties across worktrees sharing a domain (e.g. pinned ``""``) in
    favor of runs launched from the caller's workspace.
    """
    runs = list_runs(alive_only=alive_only, domain_id=domain_id, include_legacy=include_legacy)
    return select_run(runs, domain_id=domain_id)


def workspace_pinned_domain(cwd: str | Path | None = None) -> str | None:
    """Find the workspace's hosted or blueprint domain when its default is idle."""
    if not REGISTRY_DIR.is_dir():
        return None
    try:
        current_ws = resolve_workspace_dir(cwd)
    except OSError:
        return None
    default_dom = default_domain_id(current_ws)
    runs = list_runs(alive_only=True)
    if any(run.domain_id == default_dom for run in runs):
        return None
    for run in reversed(runs):
        if run.has_automatic_domain and run.cwd and _in_workspace(run.cwd, current_ws):
            return run.domain_id
    return None


def adopt_workspace_pinned_domain(config: GlobalConfig) -> None:
    """Resolve the workspace domain again unless the caller selected one explicitly."""
    if "domain_id" in config.model_fields_set:
        return
    pinned = workspace_pinned_domain()
    effective = pinned if pinned is not None else default_domain_id()
    if config.domain_id != effective:
        config.domain_id = effective
        config.model_fields_set.discard("domain_id")


def stop_entry(entry: RunEntry, force: bool = False) -> tuple[str, bool]:
    """Stop a DimOS instance by registry entry.

    Returns (message, success) for the CLI to display.

    Every signal follows a check that the PID belongs to the run. A process
    that cannot be verified is not signalled, and its entry stays.
    """
    sig = signal.SIGKILL if force else signal.SIGTERM
    sig_name = "SIGKILL" if force else "SIGTERM"
    unverified = (
        f"Cannot verify that PID {entry.pid} is run {entry.run_id}, so it was not signalled. "
        f"If the run is gone, delete {entry.registry_path}"
    )

    state = entry.process_state()
    if state is ProcessState.UNVERIFIED:
        return (unverified, False)
    if state is ProcessState.RUNNING:
        try:
            os.kill(entry.pid, sig)
        except ProcessLookupError:
            state = ProcessState.GONE
        except PermissionError:
            return (f"Not permitted to signal PID {entry.pid}, the run is still up", False)
    if state is ProcessState.GONE:
        _remove_dead(entry)
        return ("Process already dead, cleaning registry", True)

    # From here the watchdog of the run kills what the run leaves behind.
    if not force:
        deadline = time.monotonic() + RUN_SHUTDOWN_TIMEOUT
        while (state := entry.process_state()) is not ProcessState.GONE:
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(0.1, remaining))
                continue

            if state is ProcessState.UNVERIFIED:
                return (unverified, False)
            try:
                os.kill(entry.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            else:
                for _ in range(20):
                    if not entry.is_alive():
                        break
                    time.sleep(0.1)
            entry.remove()
            return (f"Escalated to SIGKILL after {sig_name} timeout", True)

    entry.remove()
    return (f"Stopped with {sig_name}", True)
