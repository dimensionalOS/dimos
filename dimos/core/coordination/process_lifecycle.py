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
import ctypes
import os
import subprocess
import sys
import time

import psutil

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

DIMOS_RUN_ID_ENV = "DIMOS_RUN_ID"


def configure_process_scheduling() -> None:
    """Use ordinary application scheduling for macOS runtime processes.

    Darwin's task category is not inherited across process creation. Leaving
    daemon/worker children unspecified can coalesce a 20 ms control timer by
    hundreds of milliseconds. This is the category used by ``taskpolicy -a``,
    not realtime priority; explicit caller-assigned categories are preserved.
    """
    if sys.platform != "darwin":
        return
    system = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
    task = ctypes.c_uint.in_dll(system, "mach_task_self_").value
    system.task_policy_get.argtypes = [
        ctypes.c_uint,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_uint),
        ctypes.POINTER(ctypes.c_int),
    ]
    system.task_policy_set.argtypes = [
        ctypes.c_uint,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_int),
        ctypes.c_uint,
    ]
    role, count, default = ctypes.c_int(), ctypes.c_uint(1), ctypes.c_int()
    # mach/task_policy.h: TASK_CATEGORY_POLICY=1, TASK_UNSPECIFIED=0,
    # TASK_DEFAULT_APPLICATION=7, TASK_CATEGORY_POLICY_COUNT=1.
    result = system.task_policy_get(
        task, 1, ctypes.byref(role), ctypes.byref(count), ctypes.byref(default)
    )
    if result == 0 and role.value == 0:
        role.value = 7
        result = system.task_policy_set(task, 1, ctypes.byref(role), 1)
    if result != 0:
        logger.warning("Could not configure macOS runtime scheduling", kernel_result=result)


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


def wait_for_pid_exit(pid: int, poll_interval: float = 0.5) -> None:
    while is_pid_alive(pid):
        time.sleep(poll_interval)
