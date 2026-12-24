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

"""Daemonization and health-check support for DimOS processes."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from contextlib import ExitStack
from dataclasses import dataclass, field
import json
import os
import signal
import sys
from typing import TYPE_CHECKING, Any

from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV
from dimos.core.process_output import redirect_output
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from pathlib import Path

    from dimos.core.coordination.blueprint_config.parsed import ParsedBlueprintConfig
    from dimos.core.coordination.blueprints import Blueprint
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    from dimos.core.module import ModuleBase

logger = setup_logger()

DAEMON_STATUS_FD_ENV = "_DIMOS_DAEMON_STATUS_FD"


def health_check(coordinator: ModuleCoordinator) -> bool:
    """Verify all coordinator workers are alive after build.

    .. deprecated:: 0.1.0
        Use ``coordinator.health_check()`` directly.
    """
    return coordinator.health_check()


def fork_daemon(log_dir: Path) -> tuple[int, int]:
    """Double-fork into a daemon, keeping a status pipe to the launcher.

    Returns ``(daemon_pgid, read_fd)`` in the launcher and ``(0, write_fd)``
    in the daemon grandchild — test the first element like ``os.fork()``.
    The intermediate child calls ``setsid`` before forking again, so
    ``daemon_pgid`` covers the grandchild and everything it spawns.

    Building must happen in the grandchild: zenoh's process-global runtime
    does not survive fork, so the daemon must not inherit any open sessions.
    The grandchild keeps the launcher's stdio so startup output still reaches
    the terminal; it must call ``detach_stdio`` and
    ``write_daemon_status`` once startup succeeds or fails.

    The grandchild re-execs the CLI before building. The launcher's imports
    initialize native libraries that are unsafe in a forked interpreter even
    if no transport sessions have been opened: CoreFoundation on macOS, and
    on Linux PortAudio (loaded by ``import sounddevice``), whose PulseAudio
    backend runs a thread that fork does not copy, so ``Pa_Terminate`` waits
    for it forever when the daemon exits.
    """
    inherited_fd = os.environ.pop(DAEMON_STATUS_FD_ENV, None)
    if inherited_fd is not None:
        write_fd = int(inherited_fd)
        # Keep the pipe across this exec only, not later worker/watchdog execs.
        os.set_inheritable(write_fd, False)
        return 0, write_fd

    log_dir.mkdir(parents=True, exist_ok=True)
    # Anything buffered would otherwise be flushed by both processes.
    sys.stdout.flush()
    sys.stderr.flush()
    read_fd, write_fd = os.pipe()
    os.set_inheritable(write_fd, True)
    exec_env = os.environ | {DAEMON_STATUS_FD_ENV: str(write_fd)}
    # Preserve interpreter flags and both console-script/python -m entry.
    exec_argv = [sys.executable, *sys.orig_argv[1:]]

    pid = os.fork()
    if pid > 0:
        os.close(write_fd)
        os.waitpid(pid, 0)  # The intermediate exits immediately; don't leave a zombie.
        return pid, read_fd

    os.close(read_fd)
    os.setsid()

    # Second fork — can never reacquire a controlling terminal
    if os.fork() > 0:
        os._exit(0)
    os.execve(sys.executable, exec_argv, exec_env)


def detach_stdio(*, or_devnull: bool = False) -> None:
    """Let go of the terminal. What the coordinator prints goes to a file of the run.

    With `or_devnull` it is thrown away if that file cannot be opened.
    """
    with open(os.devnull) as devnull:
        os.dup2(devnull.fileno(), 0)
    redirect_output("coordinator", or_devnull=or_devnull)


def write_daemon_status(fd: int, status: dict[str, Any]) -> None:
    """Send one JSON status line to the launcher; tolerate a vanished reader."""
    try:
        os.write(fd, (json.dumps(status) + "\n").encode())
    except BrokenPipeError:
        pass


def read_daemon_status(fd: int) -> dict[str, Any] | None:
    """Read the daemon's status line; ``None`` if it died before reporting."""
    with os.fdopen(fd) as pipe:
        line = pipe.readline()
    try:
        return json.loads(line)  # type: ignore[no-any-return]
    except json.JSONDecodeError:
        return None


def install_signal_handlers(
    run_id: str,
    coordinator: ModuleCoordinator,
    *,
    sigint: bool = True,
) -> set[int]:
    """Request shutdown on SIGTERM/SIGINT/SIGHUP and return the set the handlers update.

    When `sigint` is False, SIGINT keeps the caller's handler. CLI runs handle
    all three signals in all modes. Under `nohup`, SIGHUP stays ignored.

    The watchdog sweeps strays after exit. Sweeping here would kill and reap
    multiprocessing's resource tracker before its owning interpreter cleans up.
    """

    received: set[int] = set()

    def _shutdown(signum: int, frame: object) -> None:
        received.add(signum)
        logger.info("Received signal, shutting down", signal=signum, run_id=run_id)
        coordinator.shutdown()

    def _hangup(signum: int, frame: object) -> None:
        # A shell sends one more as it exits.
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
        # The terminal is gone, and a print() to it raises. In a stop() that would be the end
        # of the stop. Each worker is told with its shutdown request.
        detach_stdio(or_devnull=True)
        _shutdown(signum, frame)

    signal.signal(signal.SIGTERM, _shutdown)
    if sigint:
        signal.signal(signal.SIGINT, _shutdown)
    if signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:
        signal.signal(signal.SIGHUP, _hangup)
    return received


@dataclass
class StartupState:
    """Share one run's pre-recording snapshot and live signals with its readiness callback."""

    already_finished: bool = False
    shutdown_signals: set[int] = field(default_factory=set)

    def cancelled(self, coordinator: ModuleCoordinator) -> bool:
        return bool(self.shutdown_signals) or (
            not self.already_finished and coordinator.shutdown_requested
        )


def run_coordinator(
    blueprint: Blueprint,
    config: ParsedBlueprintConfig,
    *,
    run_id: str,
    log_dir: str | os.PathLike[str],
    rpc_name: str | None = None,
    module_rpc_namespace: str | None = None,
    remote_module_refs: Mapping[tuple[str, str], tuple[type[ModuleBase] | frozenset[str], str]]
    | None = None,
    sigint: bool = True,
    on_ready: Callable[[ModuleCoordinator], None] | None = None,
    startup_state: StartupState | None = None,
) -> None:
    """Build, serve RPC, start recording, call ``on_ready`` and loop until a signal.

    A short replay can finish successfully during RPC startup. The caller owns
    any registry entry.
    """
    from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    from dimos.core.coordination.process_lifecycle import spawn_watchdog
    from dimos.memory.tap import recording

    os.environ[DIMOS_RUN_ID_ENV] = run_id
    os.environ["DIMOS_RUN_LOG_DIR"] = os.path.abspath(log_dir)
    if startup_state is None:
        startup_state = StartupState()
    hangups: list[int] = []

    def note_hangup(signum: int, frame: object) -> None:
        # The terminal is gone, and a print() to it raises.
        detach_stdio(or_devnull=True)
        hangups.append(signum)

    # The default action would end this process during the build, with its modules started.
    # Under nohup the signal stays ignored.
    before_build = signal.getsignal(signal.SIGHUP)
    if before_build != signal.SIG_IGN:
        signal.signal(signal.SIGHUP, note_hangup)

    def check_startup() -> None:
        # A blocked SIGHUP stays pending unless a different thread received it.
        if before_build != signal.SIG_IGN and (hangups or signal.SIGHUP in signal.sigpending()):
            if not hangups:
                detach_stdio(or_devnull=True)
            logger.info("Received signal, shutting down", signal=signal.SIGHUP, run_id=run_id)
            raise RuntimeError("shutdown requested during startup")

    # A child process does not inherit a handler. It inherits the blocked signal of the
    # thread that starts it. A hangup would kill the forkserver, which starts with the first
    # worker. Every worker then reads as exited, and the coordinator would not wait for them
    # to stop their modules.
    with ExitStack() as startup:
        old_mask = signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGHUP})
        try:
            # Build can launch detached viewers before a module fails to start. Arm the
            # sweep first so startup failures receive the same cleanup as normal exits.
            spawn_watchdog(run_id, log_dir=log_dir)
            coordinator = ModuleCoordinator.build(
                blueprint,
                config,
                reserve_rpc_name=rpc_name or CoordinatorRPC.NAME,
                check_startup=check_startup,
                module_rpc_namespace=module_rpc_namespace,
                remote_module_refs=remote_module_refs,
            )
            startup.callback(coordinator.stop)
            if not coordinator.health_check():
                raise RuntimeError("health check failed, a worker process died")
            coordinator.start_rpc_service(name=rpc_name)
            startup_state.shutdown_signals = install_signal_handlers(
                run_id, coordinator, sigint=sigint
            )
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, old_mask)
            # Nothing took its place: the build failed.
            if signal.getsignal(signal.SIGHUP) is note_hangup:
                signal.signal(signal.SIGHUP, before_build)
        if hangups:
            # The run was built for a terminal that is gone by now.
            signal.raise_signal(signal.SIGHUP)
        # A short replay can already have finished and requested a normal shutdown over RPC.
        startup_state.already_finished = coordinator.shutdown_requested
        if startup_state.shutdown_signals:
            raise RuntimeError("shutdown requested during startup")
        with recording(coordinator):
            if startup_state.cancelled(coordinator):
                return
            if on_ready is not None:
                on_ready(coordinator)
            if coordinator.shutdown_requested:
                return
            startup.pop_all()  # loop() stops the coordinator in its own finally block.
            coordinator.loop()
