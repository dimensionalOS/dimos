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

import asyncio
from collections.abc import Callable
import contextlib
from pathlib import Path
import time
from typing import Any

from fastapi.testclient import TestClient
import pytest
import watchfiles
import watchfiles.main

from experimental.gateway import events
from experimental.gateway.state import State

# long enough that only a file event or the child exiting can explain a prompt publish
NO_STALE_CHECK_S = 60.0
# a short batch so the tests answer in well under a second
TEST_DEBOUNCE_MS = 50


async def until(check: Callable[[], bool], seconds: float = 5.0) -> None:
    deadline = time.monotonic() + seconds
    while not check():
        assert time.monotonic() < deadline, "timed out"
        await asyncio.sleep(0.02)


@pytest.fixture
def watchers(monkeypatch: pytest.MonkeyPatch) -> list[Any]:
    """The OS file watchers awatch has opened: a change made after one opens is seen."""
    opened: list[Any] = []
    open_watcher = watchfiles.main.RustNotify

    def recorded(*args: Any) -> Any:
        opened.append(open_watcher(*args))
        return opened[-1]

    monkeypatch.setattr(watchfiles.main, "RustNotify", recorded)
    return opened


@pytest.mark.parametrize(
    "folder",
    [
        "dimos/robot",
        "packages/dimos-unitree/python/dimos/robot",
        # the generated lists of names: a new blueprint is listed once its package's file is regenerated
        "dimos/registry",
        "packages/dimos-unitree/python/dimos/registry",
    ],
)
def test_a_blueprint_file_or_registry_file_added_relists(
    tmp_path: Path, watchers: list[Any], folder: str
) -> None:
    robot_dir = tmp_path / folder
    robot_dir.mkdir(parents=True)
    (robot_dir / "old_robot.py").write_text("blueprint = None\n")
    reported: list[tuple[list[str], list[str]]] = []
    listings: list[list[str]] = []

    async def relist() -> list[str]:
        listings.append(sorted(path.stem for path in robot_dir.glob("*.py")))
        return listings[-1]

    async def scenario() -> None:
        watcher = asyncio.create_task(
            events.watch_blueprints(
                tmp_path,
                relist,
                lambda added, removed: reported.append((added, removed)),
                debounce_ms=TEST_DEBOUNCE_MS,
            )
        )
        # the first listing is what a change is compared with
        await until(lambda: bool(watchers and listings))
        (robot_dir / "new_robot.py").write_text("blueprint = None\n")
        await until(lambda: bool(reported))
        watcher.cancel()

    asyncio.run(scenario())
    assert reported == [(["new_robot"], [])]


async def test_blueprint_watcher_follows_a_new_virtualenv(
    tmp_path: Path, watchers: list[Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(events.constants, "STALE_RUN_CHECK_S", 0.02)
    site = tmp_path / ".venv/lib/python3.12/site-packages"
    listings: list[list[str]] = []
    changes: list[list[str]] = []

    async def relist() -> list[str]:
        listings.append(sorted(path.stem for path in site.glob("*.dist-info")))
        return listings[-1]

    watcher = asyncio.create_task(
        events.watch_blueprints(
            tmp_path,
            relist,
            lambda added, removed: changes.append(added),
            debounce_ms=TEST_DEBOUNCE_MS,
        )
    )
    try:
        await until(lambda: bool(listings))
        site.mkdir(parents=True)
        python = tmp_path / ".venv/bin/python"
        python.parent.mkdir()
        python.touch()
        await until(lambda: bool(watchers) and len(listings) > 1)
        (site / "new_robot.dist-info").mkdir()
        await until(lambda: bool(changes))
        assert changes == [["new_robot"]]
    finally:
        watcher.cancel()
        await asyncio.gather(watcher, return_exceptions=True)


def test_only_sources_and_installs_wake_the_blueprint_watcher() -> None:
    added = watchfiles.Change.added
    assert events.is_blueprint_source(added, "/dimos/robot/go2/blueprints.py")
    assert events.is_blueprint_source(added, "/dimos/robot/new_robot")
    assert not events.is_blueprint_source(added, "/dimos/robot/__pycache__/go2.cpython-312.pyc")
    assert not events.is_blueprint_source(added, "/dimos/robot/notes.txt")
    assert events.is_installed_package(added, "/site-packages/dimos_extra-1.0.dist-info")
    assert not events.is_installed_package(added, "/site-packages/numpy")


def launch_phases(sent: list[tuple[str, Any]]) -> list[str]:
    return [payload["launch"]["phase"] for _, payload in sent if payload.get("launch")]


def watch_a_launch(
    client: TestClient,
    state: State,
    sent: list[tuple[str, Any]],
    watchers: list[Any],
    blueprint: str,
    phase: str,
) -> None:
    async def scenario() -> None:
        watcher = asyncio.create_task(
            events.watch_launch(
                state.bus, stale_check_s=NO_STALE_CHECK_S, debounce_ms=TEST_DEBOUNCE_MS
            )
        )
        await until(lambda: bool(watchers))
        await asyncio.to_thread(client.post, "/active/launch", json={"blueprint": blueprint})
        await until(lambda: phase in launch_phases(sent))
        watcher.cancel()

    asyncio.run(scenario())


def test_a_registered_run_is_published_as_running(
    client: TestClient, state: State, sent: list[tuple[str, Any]], watchers: list[Any]
) -> None:
    watch_a_launch(client, state, sent, watchers, "demo", "running")


def test_a_launch_whose_child_exits_is_published_as_failed(
    client: TestClient, state: State, sent: list[tuple[str, Any]], watchers: list[Any]
) -> None:
    watch_a_launch(client, state, sent, watchers, "fail", "failed")


def test_a_terminal_run_starting_or_ending_is_a_launch_event() -> None:
    sent: list[str] = []
    bus = events.Bus("ns", lambda key, _payload: sent.append(key))
    for run_id in (None, "run-1", "run-1", None):
        bus.active({"runId": run_id, "launch": None})
    assert sent == ["ns/dimos/events/launch"] * 3


def test_a_growing_run_log_or_launch_output_is_a_log_event(
    home: Path, state: State, sent: list[tuple[str, Any]], watchers: list[Any]
) -> None:
    from experimental.gateway import launches, logs

    run_log = logs.logs_dirs(state.dimos_dir)[0] / "run-1" / "main.jsonl"
    run_log.parent.mkdir(parents=True)

    async def scenario() -> None:
        watcher = asyncio.create_task(
            events.watch_logs(state.bus, state.dimos_dir, debounce_ms=TEST_DEBOUNCE_MS)
        )
        await until(lambda: bool(watchers))
        run_log.write_text('{"event": "hello"}\n')
        await until(lambda: {"type": "log", "run": "run-1"} in [p for _, p in sent])
        launches.launch_log().write_text("step 1\n")
        await until(lambda: {"type": "log", "run": "launch"} in [p for _, p in sent])
        # a file beside them that isn't a log is not news
        (run_log.parent / "notes.txt").write_text("x")
        await asyncio.sleep(TEST_DEBOUNCE_MS / 1000 * 4)
        watcher.cancel()

    asyncio.run(scenario())
    assert {key for key, _ in sent} == {"ns/dimos/events/log"}


def test_a_slow_run_id_lookup_never_holds_up_the_log_events(
    home: Path, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A relaunch can hold the launch lock for minutes; log events keep coming while the run id waits for it."""
    import json
    import threading

    from experimental.gateway import constants, launches, logs

    held = threading.Event()
    lookups: list[None] = []

    def lookup() -> None:
        lookups.append(None)
        if len(lookups) == 1:
            held.wait()
        else:
            loop.call_soon_threadsafe(looked_again.set)

    monkeypatch.setattr(launches, "find_launch_run_id", lookup)
    monkeypatch.setattr(events.Bus, "launch_wants_run_id", property(lambda _bus: True))
    run_log = logs.logs_dirs(state.dimos_dir)[0] / "run-1" / constants.RUN_LOG_FILE_NAME
    run_log.parent.mkdir(parents=True)

    loop: asyncio.AbstractEventLoop
    looked_again: asyncio.Event

    async def scenario() -> None:
        nonlocal loop, looked_again
        loop = asyncio.get_running_loop()
        looked_again = asyncio.Event()
        received: asyncio.Queue[Any] = asyncio.Queue()
        bus = events.Bus(
            "ns",
            lambda _key, payload: loop.call_soon_threadsafe(
                received.put_nowait, json.loads(payload)
            ),
        )
        opened = asyncio.Event()
        open_watcher = watchfiles.main.RustNotify

        def recorded(*args: Any) -> Any:
            watcher = open_watcher(*args)
            loop.call_soon_threadsafe(opened.set)
            return watcher

        monkeypatch.setattr(watchfiles.main, "RustNotify", recorded)
        # the lookups the watcher starts: the retry must come from the first one, not from a later write's own
        started: list[str] = []
        create_task = asyncio.create_task

        def counted(coro: Any, **kwargs: Any) -> asyncio.Task[Any]:
            started.append(coro.__name__)
            return create_task(coro, **kwargs)

        watcher = asyncio.create_task(events.watch_logs(bus, state.dimos_dir))
        monkeypatch.setattr(asyncio, "create_task", counted)
        try:
            await opened.wait()
            run_log.write_text('{"event": "hello"}\n')
            assert await received.get() == {"type": "log", "run": "run-1"}
            # the lookup is still blocked on the lock, and the next log write is still published
            launches.launch_log().write_text("step 1\n")
            # (the OS may report the first write twice)
            while (event := await received.get()) != {"type": "log", "run": "launch"}:
                assert event == {"type": "log", "run": "run-1"}
            # once the lock is free, a log written meanwhile gets its own lookup
            held.set()
            await looked_again.wait()
            assert started == ["learn_run_id"]
        finally:
            held.set()
            watcher.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await watcher

    asyncio.run(scenario())
