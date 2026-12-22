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

"""Process-lifecycle utilities: tag descendants by run id, sweep strays.

Every descendant of a `dimos run` invocation inherits a tag env var
(default `DIMOS_RUN_ID`) in its environment. kill_run_processes scans the
system via psutil and terminates any process whose environment matches a
given run id. The tag env var is configurable so other entry points (e.g.
the pytest harness) can reuse the same sweep with their own tag.

spawn_watchdog launches a small sidecar process that watches the main
PID; when main dies for any reason (including SIGKILL) the sidecar invokes
the sweep so workers and grandchildren cannot survive as orphans.
"""

from __future__ import annotations

from collections.abc import Iterable
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import psutil

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

DIMOS_RUN_ID_ENV = "DIMOS_RUN_ID"
_PROC_ROOT = Path("/proc") if sys.platform == "linux" else None


def _iter_matching_processes(
    run_id: str, exclude_pids: frozenset[int], *, env_var: str = DIMOS_RUN_ID_ENV
) -> list[psutil.Process]:
    """Return live processes whose environment contains env_var=run_id."""
    matches: list[psutil.Process] = []
    for proc in psutil.process_iter(attrs=["pid"]):
        pid = proc.info["pid"]
        if pid in exclude_pids:
            continue
        try:
            env = proc.environ()
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            continue
        except OSError:
            # /proc entry may transiently fail on slow systems.
            continue
        if env.get(env_var) == run_id:
            matches.append(proc)
    return matches


def kill_run_processes(
    run_id: str,
    *,
    exclude_pids: Iterable[int] = (),
    term_timeout: float = 2.0,
    kill_timeout: float = 1.0,
    env_var: str = DIMOS_RUN_ID_ENV,
) -> int:
    """Terminate every process tagged with `env_var == run_id`."""
    excluded = frozenset({os.getpid(), *exclude_pids})
    targets = _iter_matching_processes(run_id, excluded, env_var=env_var)
    if not targets:
        return 0

    for proc in targets:
        try:
            proc.terminate()
        except psutil.NoSuchProcess:
            pass

    _, alive = psutil.wait_procs(targets, timeout=term_timeout)
    if alive:
        for proc in alive:
            try:
                proc.kill()
            except psutil.NoSuchProcess:
                pass
        psutil.wait_procs(alive, timeout=kill_timeout)

    return len(targets)


def spawn_watchdog(
    run_id: str,
    log_dir: str | os.PathLike[str] | None = None,
    *,
    env_var: str = DIMOS_RUN_ID_ENV,
) -> subprocess.Popen[bytes]:
    """Launch a sidecar that kills run processes if main dies abruptly.

    The sidecar sweeps processes tagged with ``env_var``; that var is stripped
    from the sidecar's own env (so it never sweeps itself) and its name is
    passed through ``DIMOS_WATCHDOG_TARGET_ENV`` so the sidecar knows which tag
    to match.
    """
    env = {k: v for k, v in os.environ.items() if k != env_var}
    env["DIMOS_WATCHDOG_TARGET_ENV"] = env_var
    if log_dir is not None:
        env["DIMOS_RUN_LOG_DIR"] = str(log_dir)

    main_pid = os.getpid()
    cmd = [
        sys.executable,
        "-m",
        "dimos.core.coordination.watchdog_main",
        str(main_pid),
        run_id,
    ]
    proc = subprocess.Popen(
        cmd,
        env=env,
        start_new_session=True,
        close_fds=True,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return proc


def is_pid_alive(pid: int) -> bool:
    """Check for a running process without reaping another owner's child."""
    try:
        # Signal 0 also succeeds for zombies. They have exited, even if their
        # parent has not collected the status yet.
        return psutil.Process(pid).status() not in (psutil.STATUS_ZOMBIE, psutil.STATUS_DEAD)
    except psutil.NoSuchProcess:
        return False
    except psutil.AccessDenied:
        return True


def process_start_id(pid: int) -> str | None:
    """Use boot-relative ticks on Linux and the exact creation time elsewhere."""
    if _PROC_ROOT is None:
        started = started_time(pid)
        return f"time:{pid}:{started}" if started is not None else None
    try:
        # Field 22 counts ticks since boot. Field 2 (comm) may contain spaces and ')'.
        stat = (_PROC_ROOT / f"{pid}/stat").read_bytes()
        start_ticks = int(stat.rsplit(b")", 1)[1].split()[19])
    except (OSError, IndexError, ValueError):
        return None
    try:
        boot_id = (_PROC_ROOT / "sys/kernel/random/boot_id").read_text(encoding="ascii").strip()
    except (OSError, ValueError):
        boot_id = ""
    return f"{boot_id}:{pid}:{start_ticks}"


def matches_start_id(
    saved: str, current: str | None, *, pid: int, for_stop: bool = False
) -> bool | None:
    """Only comparable readings can prove reuse. A partial Linux ID is for display only."""
    for identity in (saved, current):
        if not isinstance(identity, str):
            return None
        parts = identity.split(":")
        if len(parts) != 3 or parts[1] != str(pid) or pid <= 0:
            return None
        source, _, stamp = parts
        if source == "time":
            try:
                started = float(stamp)
            except ValueError:
                return None
            if not math.isfinite(started) or started <= 0 or str(started) != stamp:
                return None
        elif not re.fullmatch(r"[A-Za-z0-9-]*", source) or not re.fullmatch(
            r"0|[1-9][0-9]*", stamp
        ):
            return None
    if current is None or saved.startswith("time:") != current.startswith("time:"):
        return None
    if saved.startswith(":"):
        return None if for_stop else saved[1:] == current.partition(":")[2]
    if current.startswith(":"):
        return None
    return saved == current


def started_time(pid: int) -> float | None:
    """Wall-clock start time. On Linux it shifts when the system clock is corrected."""
    try:
        return float(psutil.Process(pid).create_time())
    except (psutil.NoSuchProcess, psutil.AccessDenied):
        return None


def wait_for_pid_exit(pid: int, poll_interval: float = 0.5) -> None:
    while is_pid_alive(pid):
        time.sleep(poll_interval)
