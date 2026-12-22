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

from contextlib import contextmanager
from dataclasses import asdict, dataclass, field, fields
import fcntl
import json
import os
from os import O_RDONLY, close, open as open_fd
from pathlib import Path
import re
import secrets
import signal
import time
from typing import TYPE_CHECKING

from dimos.constants import RUN_SHUTDOWN_TIMEOUT, STATE_DIR
from dimos.core.config_secrets import SECRET_CONFIG_FIELDS, config_field_name, without_secret_values
from dimos.core.coordination import process_lifecycle
from dimos.core.coordination.process_lifecycle import (
    is_pid_alive as is_pid_alive,
    kill_run_processes,
)
from dimos.core.domain_id import default_domain_id, resolve_workspace_dir
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.core.global_config import GlobalConfig

logger = setup_logger()

REGISTRY_DIR = STATE_DIR / "runs"
_PID_REUSE_TOLERANCE_S = 1.0


@contextmanager
def _registry_lock() -> Iterator[None]:
    """Serialize replacements with conditional removal and exit marking across processes."""
    descriptor = open_fd(REGISTRY_DIR, O_RDONLY)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX)
        yield
    finally:
        close(descriptor)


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
    process_start_id: str | None = None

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
        """Replace the entry atomically so readers never see a partial record."""
        REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
        writer_pid = os.getpid()
        if self.pid == writer_pid and self.process_start_id is None:
            # Keep a failed reading distinct from legacy entries with no field.
            self.process_start_id = process_lifecycle.process_start_id(writer_pid) or ""
        # not *.json, so list_runs never reads it
        partial = self.registry_path.with_name(f"{self.registry_path.name}.{writer_pid}.tmp")
        with _registry_lock():
            partial.write_text(json.dumps(asdict(self), indent=2))
            partial.replace(self.registry_path)
            self.registry_path.with_suffix(".exited").unlink(missing_ok=True)

    def remove(self) -> None:
        """Leave a later registration under the same ID intact."""
        if not REGISTRY_DIR.is_dir():
            return
        with _registry_lock():
            if self.still_registered():
                self.registry_path.unlink(missing_ok=True)
                self.registry_path.with_suffix(".exited").unlink(missing_ok=True)

    def still_registered(self) -> bool:
        """A stale reader must not mark a replacement registration as exited."""
        if not is_safe_run_id(self.run_id):
            return False
        try:
            return RunEntry.load(self.registry_path) == self
        except (OSError, ValueError, TypeError, AttributeError):
            return False

    @classmethod
    def load(cls, path: Path) -> RunEntry:
        """Load a RunEntry from a JSON file. Unknown keys are dropped so
        registry files written by older dimos versions still load.
        """
        data = json.loads(path.read_text())
        valid = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in data.items() if k in valid})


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


def is_safe_run_id(run_id: str) -> bool:
    """True when *run_id* names one direct child without separators or traversal."""
    return (
        isinstance(run_id, str)
        and bool(run_id)
        and run_id not in (".", "..")
        and "/" not in run_id
        and "\\" not in run_id
        and "\x00" not in run_id
    )


def is_live_run(
    run: RunEntry, *, for_stop: bool = False, child_start_id: str | None = None
) -> bool | None:
    """Check the registered process identity independently of wall-clock corrections.

    A legacy timestamp or ticks without a boot ID can guide log lookup, but
    neither proves that a signal would reach the registered process. None
    means a reading is missing, so we cannot assume the run has stopped.
    """
    if not is_safe_run_id(run.run_id) or type(run.pid) is not int or run.pid <= 0:
        return None
    exited = run.registry_path.with_suffix(".exited")
    try:
        if exited.exists():
            return False
        if not run.registry_path.is_file():
            return None
        if not is_pid_alive(run.pid):
            # Keep the custom log path and the original registration timestamp.
            # Readers in later processes must remember a confirmed exit too.
            with _registry_lock():
                if run.still_registered():
                    exited.touch()
            return False
    except OSError:
        return None
    saved = run.process_start_id if run.process_start_id is not None else child_start_id
    if saved is not None:
        return process_lifecycle.matches_start_id(
            saved, process_lifecycle.process_start_id(run.pid), pid=run.pid, for_stop=for_stop
        )
    if for_stop:
        return False
    pid_started = process_lifecycle.started_time(run.pid)
    if pid_started is None:
        return True
    try:
        registered_at = run.registry_path.stat().st_mtime
    except OSError:
        return None
    return pid_started <= registered_at + _PID_REUSE_TOLERANCE_S


def run_states(runs: list[RunEntry]) -> dict[str, bool | None]:
    """Resolve competing registrations before filtering by domain or run ID.

    A full match rules out a legacy or ticks-only claim on that PID. Missing
    readings leave competing claims unresolved and block automatic fallback.
    """
    states = {run.run_id: is_live_run(run) for run in runs}
    verified: set[int] = set()
    uncertain: set[int] = set()
    for run in runs:
        if states[run.run_id] is None:
            uncertain.add(run.pid)
        elif (
            states[run.run_id] and run.process_start_id and not run.process_start_id.startswith(":")
        ):
            verified.add(run.pid)
    for run in runs:
        if not states[run.run_id]:
            continue
        if run.pid in uncertain:
            states[run.run_id] = None
        elif run.pid in verified and (
            not run.process_start_id or run.process_start_id.startswith(":")
        ):
            states[run.run_id] = False
    return states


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


class UnverifiedRunError(ValueError):
    """The registry cannot identify a safe target."""


def _load_registration(path: Path) -> RunEntry:
    entry = RunEntry.load(path)
    if not is_safe_run_id(entry.run_id) or entry.registry_path != path:
        raise ValueError("invalid run ID")
    if type(entry.pid) is not int or entry.pid <= 0:
        raise ValueError("invalid PID")
    return entry


def _registrations(*, strict: bool = False) -> list[RunEntry]:
    entries: list[RunEntry] = []
    for registry_path in sorted(REGISTRY_DIR.glob("*.json")):
        try:
            entry = _load_registration(registry_path)
        except FileNotFoundError:
            continue
        except Exception as error:
            if strict:
                raise UnverifiedRunError(
                    f"Cannot read registration {registry_path.name}"
                ) from error
            logger.warning("Skipping corrupt registry entry", path=str(registry_path))
            continue
        entries.append(entry)
    return entries


def list_runs(
    alive_only: bool = True,
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
) -> list[RunEntry]:
    """Read matching runs without pruning stopped entries needed for saved log lookup."""
    entries = _registrations()
    states = run_states(entries) if alive_only else {}
    return [
        entry
        for entry in entries
        if (not alive_only or states[entry.run_id])
        and _matches_domain(entry, domain_id, include_legacy=include_legacy)
    ]


def cleanup_stale() -> int:
    """Remove registry entries for dead processes. Returns count removed.

    Before removing each stale entry, sweeps any descendants that outlived their
    main process (e.g., because main was SIGKILL'd and the watchdog also died).
    Sweep runs strictly on entries whose main PID is dead. A live run is never
    swept, so concurrent `dimos run` invocations are safe.
    """

    REGISTRY_DIR.mkdir(parents=True, exist_ok=True)
    removed = 0
    for registry_path in list(REGISTRY_DIR.glob("*.json")):
        with _registry_lock():
            try:
                entry = _load_registration(registry_path)
            except OSError:
                continue
            except (ValueError, TypeError, AttributeError):
                registry_path.unlink(missing_ok=True)
                removed += 1
                continue
        if is_pid_alive(entry.pid) or not entry.still_registered():
            continue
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
    return removed


def get_most_recent(
    alive_only: bool = True,
    *,
    domain_id: str | None = None,
    include_legacy: bool = False,
    for_stop: bool = False,
    report_unknown: bool = False,
) -> RunEntry | None:
    """Return the most recently created run entry (optionally scoped to *domain_id*).

    When *domain_id* is given, prefers an exact domain match over legacy entries
    and breaks ties across worktrees sharing a domain (e.g. pinned ``""``) in
    favor of runs launched from the caller's workspace.
    """
    runs = _registrations(strict=for_stop)
    states = run_states(runs) if alive_only or for_stop else {}
    # Select before discarding unknowns. Otherwise a transient read failure
    # redirects a stop to the next (unrelated) live registration.
    candidates = [
        run
        for run in runs
        if states.get(run.run_id) is not False
        and _matches_domain(run, domain_id, include_legacy=include_legacy)
    ]
    selected = select_run(candidates, domain_id=domain_id)
    if selected and states and states[selected.run_id] is None:
        if for_stop or report_unknown:
            raise UnverifiedRunError(f"Cannot verify registration {selected.run_id}")
        return None
    return selected


def workspace_pinned_domain(cwd: str | Path | None = None) -> str | None:
    """Find the workspace's hosted or blueprint domain when its default is idle."""
    if not REGISTRY_DIR.is_dir():
        return None
    try:
        current_ws = resolve_workspace_dir(cwd)
    except OSError:
        return None
    default_dom = default_domain_id(current_ws)
    registered = _registrations()
    states = run_states(registered)
    runs = [run for run in registered if states[run.run_id] is not False]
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


def _signal_entry(
    entry: RunEntry, sig: signal.Signals, start_id: str | None, *, after_term: bool = False
) -> bool:
    """Pin the target before verifying it on systems with PID descriptors."""
    if type(entry.pid) is not int or entry.pid <= 0:
        return False
    if not entry.still_registered():
        # The run unregisters before it finishes recording. Only a missing
        # registration after our own TERM can be excused, never a replacement.
        if not after_term:
            return False
        try:
            entry.registry_path.lstat()
        except FileNotFoundError:
            pass
        else:
            return False
    open_pid = getattr(os, "pidfd_open", None)
    send_signal = getattr(signal, "pidfd_send_signal", None)
    descriptor = open_pid(entry.pid) if open_pid is not None and send_signal is not None else None
    try:
        if not is_pid_alive(entry.pid):
            raise ProcessLookupError
        if start_id is None or entry.registry_path.with_suffix(".exited").exists():
            return False
        if not process_lifecycle.matches_start_id(
            start_id, process_lifecycle.process_start_id(entry.pid), pid=entry.pid, for_stop=True
        ):
            return False
        if descriptor is None or send_signal is None:
            os.kill(entry.pid, sig)
        else:
            send_signal(descriptor, sig)
        return True
    finally:
        if descriptor is not None:
            os.close(descriptor)


def stop_entry(
    entry: RunEntry, force: bool = False, *, child_start_id: str | None = None
) -> tuple[str, bool]:
    """Stop a DimOS instance by registry entry.

    Returns (message, success) for the CLI to display.
    """
    sig = signal.SIGKILL if force else signal.SIGTERM
    sig_name = "SIGKILL" if force else "SIGTERM"
    start_id = entry.process_start_id if entry.process_start_id is not None else child_start_id

    try:
        if not _signal_entry(entry, sig, start_id):
            if start_id is None:
                return (
                    f"Run {entry.run_id} has no saved process start ID. No signal sent. "
                    "Stop it from its original launch environment.",
                    False,
                )
            return ("Cannot verify the registered process. No signal sent.", False)
    except ProcessLookupError:
        entry.remove()
        return ("Process already dead, cleaning registry", True)
    except OSError as error:
        return (f"Cannot send {sig_name} to the registered process. {error}", False)

    if not force:
        deadline = time.monotonic() + RUN_SHUTDOWN_TIMEOUT
        while is_pid_alive(entry.pid):
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(0.1, remaining))
                continue

            try:
                if not _signal_entry(entry, signal.SIGKILL, start_id, after_term=True):
                    return ("Cannot verify the process after SIGTERM. Skipped SIGKILL.", False)
            except ProcessLookupError:
                pass
            except OSError as error:
                return (f"Cannot escalate to SIGKILL. {error}", False)
            else:
                for _ in range(20):
                    if not is_pid_alive(entry.pid):
                        break
                    time.sleep(0.1)
            entry.remove()
            return (f"Escalated to SIGKILL after {sig_name} timeout", True)

    entry.remove()
    return (f"Stopped with {sig_name}", True)
