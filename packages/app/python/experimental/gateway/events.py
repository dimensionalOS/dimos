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

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable
from contextlib import suppress
import json
from pathlib import Path
import re
import sysconfig
from typing import TYPE_CHECKING, Any

import watchfiles

from dimos.core import run_registry
from dimos.utils.logging_config import setup_logger
from experimental.gateway import constants, launches, shared_config, store

if TYPE_CHECKING:
    from experimental.gateway.process_stats import ProcessStats

logger = setup_logger()


def resolve_namespace() -> str | None:
    namespace = shared_config.shared_config().zenoh_namespace
    if not namespace:
        return None
    if any(chunk == "" for chunk in namespace.split("/")) or re.search(r"[*?#$]", namespace):
        raise ValueError(f"zenoh namespace {namespace!r} has an empty chunk or a wildcard")
    return namespace


def resolve_connect() -> list[str]:
    from dimos.core.global_config import global_config

    value = shared_config.shared_config().zenoh_connect or global_config.zenoh_connect
    return [item.strip() for item in str(value or "").split(",") if item.strip()]


def zenoh_put(connect: list[str]) -> Callable[[str, bytes], None]:
    import zenoh

    from dimos.protocol.service.zenohservice import ZenohConfig, default_session_pool

    session = default_session_pool.acquire(ZenohConfig(connect=connect))

    def put(key: str, payload: bytes) -> None:
        try:
            session.put(key, payload, encoding=zenoh.Encoding.APPLICATION_JSON)
        except zenoh.ZError:
            logger.exception("publishing an event failed", key=key)

    return put


class Bus:
    def __init__(
        self, namespace: str | None = None, put: Callable[[str, bytes], None] | None = None
    ) -> None:
        self.namespace = namespace
        self.put = put
        self.launch_key: tuple[Any, ...] | None = None
        self.live_run_id: str | None = None

    def send(self, event: dict[str, Any]) -> None:
        if self.put is None or self.namespace is None:
            return
        self.put(f"{self.namespace}/dimos/events/{event['type']}", json.dumps(event).encode())

    @property
    def launch_wants_run_id(self) -> bool:
        """The last launch sent is starting and hasn't found its run's log yet."""
        launch_part = self.launch_key[0] if self.launch_key else None
        if launch_part is None:
            return False
        return bool(launch_part[1] == "starting" and launch_part[2] is None)

    def launch(self, launch: dict[str, Any] | None) -> None:
        launch_part = (launch["blueprint"], launch["phase"], launch["runId"]) if launch else None
        key = (launch_part, self.live_run_id)
        if key != self.launch_key:
            self.launch_key = key
            self.send({"type": "launch", "launch": launch})

    def active(self, active: dict[str, Any]) -> None:
        """launches.active()'s view: a run started outside the gateway (a terminal) starting or ending is news too."""
        self.live_run_id = active["runId"]
        self.launch(active["launch"])


async def set_on_changes(
    wake: asyncio.Event,
    paths: list[Path],
    watch_filter: Callable[[watchfiles.Change, str], bool],
    recursive: bool = True,
    debounce_ms: int = constants.FILE_EVENT_DEBOUNCE_MS,
) -> None:
    """Sets `wake` after each batch of file changes under the paths that exist."""
    existing = [path for path in paths if path.is_dir()]
    if not existing:
        return
    try:
        async for _ in watchfiles.awatch(
            *existing, watch_filter=watch_filter, recursive=recursive, debounce=debounce_ms
        ):
            wake.set()
    except Exception:
        logger.exception("watching files failed", paths=[str(path) for path in existing])


async def wait_or_timeout(wake: asyncio.Event, timeout_s: float) -> None:
    # python 3.10's wait_for raises asyncio.TimeoutError, not the builtin
    with suppress(asyncio.TimeoutError, TimeoutError):
        await asyncio.wait_for(wake.wait(), timeout_s)
    wake.clear()


# the stats subscription ends with the run
async def watch_launch(
    bus: Bus,
    stats: ProcessStats | None = None,
    stale_check_s: float = constants.STALE_RUN_CHECK_S,
    debounce_ms: int = constants.FILE_EVENT_DEBOUNCE_MS,
) -> None:
    """Publishes the launch on registry or launch.json changes, the child exiting, or a crash check."""
    registry_dir, gateway_dir = Path(run_registry.REGISTRY_DIR), store.gateway_dir()
    for directory in (registry_dir, gateway_dir):
        directory.mkdir(parents=True, exist_ok=True)
    # the OS reports resolved paths (macOS: /private/var for /var)
    registry_dir = registry_dir.resolve()
    launch_file_name = launches.launch_file().name

    def is_launch_state(_change: watchfiles.Change, path: str) -> bool:
        changed = Path(path)
        return changed.parent == registry_dir or changed.name == launch_file_name

    wake = asyncio.Event()
    loop = asyncio.get_running_loop()

    def child_exited() -> None:
        with suppress(RuntimeError):
            loop.call_soon_threadsafe(wake.set)

    launches.exit_listeners.append(child_exited)
    file_watch = asyncio.create_task(
        set_on_changes(
            wake,
            [registry_dir, gateway_dir],
            is_launch_state,
            recursive=False,
            debounce_ms=debounce_ms,
        )
    )
    failure = ""
    try:
        while True:
            try:
                bus.active(await asyncio.to_thread(launches.active))
                if stats is not None:
                    await asyncio.to_thread(stats.stop_if_nothing_runs)
                failure = ""
            except Exception as error:
                if repr(error) != failure:
                    failure = repr(error)
                    logger.exception("reading the launch failed")
            await wait_or_timeout(wake, stale_check_s)
    finally:
        launches.exit_listeners.remove(child_exited)
        file_watch.cancel()


async def watch_logs(
    bus: Bus, dimos_dir: Path, debounce_ms: int = constants.FILE_EVENT_DEBOUNCE_MS
) -> None:
    """Publishes a `log` event when a run's main.jsonl or the launch output grows (`run`: its id, or `launch`)."""
    from experimental.gateway import logs

    launch_dir = store.logs_dir()
    run_roots = logs.logs_dirs(dimos_dir)
    for directory in (launch_dir, *run_roots):
        directory.mkdir(parents=True, exist_ok=True)
    launch_file = launches.launch_log().resolve()
    resolved_roots = [root.resolve() for root in run_roots]

    def subject(path: str) -> str | None:
        changed = Path(path)
        if changed == launch_file:
            return "launch"
        if changed.name == constants.RUN_LOG_FILE_NAME and changed.parent.parent in resolved_roots:
            return changed.parent.name
        return None

    looking: asyncio.Task[None] | None = None
    # a log was written while a lookup ran: it may be the one that lookup was too early for
    written_meanwhile = False

    async def learn_run_id() -> None:
        nonlocal written_meanwhile
        while True:
            written_meanwhile = False
            try:
                await asyncio.to_thread(launches.find_launch_run_id)
                bus.active(await asyncio.to_thread(launches.active))
            except Exception:
                # the launch watcher retries on its own
                logger.exception("reading the launch failed")
            if not (written_meanwhile and bus.launch_wants_run_id):
                return

    try:
        async for changes in watchfiles.awatch(
            launch_dir,
            *run_roots,
            watch_filter=lambda _change, path: subject(path) is not None,
            debounce=debounce_ms,
        ):
            names = sorted({run for _, path in changes if (run := subject(path)) is not None})
            for name in names:
                bus.send({"type": "log", "run": name})
            if bus.launch_wants_run_id and names:
                if looking is None or looking.done():
                    # beside the log events: a relaunch can hold the launch lock for minutes while it reads its checkout
                    looking = asyncio.create_task(learn_run_id())
                else:
                    written_meanwhile = True
    except Exception:
        logger.exception("watching the logs failed")
    finally:
        if looking is not None:
            looking.cancel()


async def watch_modules(
    bus: Bus, module_ids: Callable[[], set[str]], check_s: float = constants.MODULES_CHECK_S
) -> None:
    """Publishes a `modules` event ({added, removed}: instance ids) when a module of the running blueprint is deployed
    or removed (a restart, a reload, a run starting or ending), so a page can show the RPCs of one just added.
    `module_ids` is the running blueprint's instance ids, empty when nothing runs."""
    known: set[str] | None = None
    while True:
        now: set[str] | None
        try:
            now = await asyncio.to_thread(module_ids)
        except Exception:
            logger.exception("listing the running modules failed")
            now = known
        if now is not None and known is not None and now != known:
            bus.send(
                {"type": "modules", "added": sorted(now - known), "removed": sorted(known - now)}
            )
        known = now
        await asyncio.sleep(check_s)


def is_blueprint_source(_change: watchfiles.Change, path: str) -> bool:
    """A .py file or a directory (a deleted one has no suffix either), outside __pycache__."""
    changed = Path(path)
    return "__pycache__" not in changed.parts and changed.suffix in ("", ".py")


def is_installed_package(_change: watchfiles.Change, path: str) -> bool:
    return any(".dist-info" in part for part in Path(path).parts)


def _site_dirs(dimos_dir: Path) -> tuple[Path, ...]:
    if not store.has_python(dimos_dir):
        return ()
    venv = store.venv_dir(dimos_dir)
    if (venv / "bin/python").exists():
        return tuple(sorted((venv / "lib").glob("python*/site-packages")))
    return (Path(sysconfig.get_paths()["purelib"]),)


async def watch_blueprints(
    dimos_dir: Path,
    relist: Callable[[], Awaitable[list[str]]],
    changed: Callable[[list[str], list[str]], None],
    debounce_ms: int = constants.FILE_EVENT_DEBOUNCE_MS,
) -> None:
    """Re-lists the blueprints after dimos/robot's sources, the generated registry or site-packages' installs change."""
    wake = asyncio.Event()
    # the served checkout holds dimos/ at its root, or one per package in packages/<name>/python/
    source_dirs = [dimos_dir / "dimos", *dimos_dir.glob("packages/*/python/dimos")]
    # dimos/registry holds the generated lists of names (an older checkout has them in dimos/robot/all_blueprints.py)
    blueprint_dirs = [source / name for source in source_dirs for name in ("robot", "registry")]
    # site-packages is watched one level deep: a recursive watch of a venv can exhaust inotify's watches
    sources = asyncio.create_task(
        set_on_changes(wake, blueprint_dirs, is_blueprint_source, debounce_ms=debounce_ms)
    )
    sites: tuple[Path, ...] | None = None
    installs: asyncio.Task[None] | None = None
    names: list[str] | None = None
    try:
        while True:
            if sites is not None:
                # The checkout's venv can appear after startup, outside the watched directories.
                with suppress(asyncio.TimeoutError):
                    await asyncio.wait_for(wake.wait(), constants.STALE_RUN_CHECK_S)
            current = _site_dirs(dimos_dir)
            if sites != current:
                if installs is not None:
                    installs.cancel()
                    await asyncio.gather(installs, return_exceptions=True)
                sites = current
                installs = asyncio.create_task(
                    set_on_changes(
                        wake,
                        list(sites),
                        is_installed_package,
                        recursive=False,
                        debounce_ms=debounce_ms,
                    )
                )
            elif not wake.is_set():
                continue
            wake.clear()
            try:
                listed = await relist()
            except Exception:
                logger.exception("re-listing the blueprints failed")
                continue
            if names is not None:
                added, removed = sorted(set(listed) - set(names)), sorted(set(names) - set(listed))
                if added or removed:
                    changed(added, removed)
            names = listed
    finally:
        sources.cancel()
        if installs is not None:
            installs.cancel()
