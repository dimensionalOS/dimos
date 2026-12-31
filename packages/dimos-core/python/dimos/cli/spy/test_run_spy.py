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

"""CLI arg handling for `dimos spy`: --transport parsing, validation, LCM-only alias."""

from collections.abc import Iterator
from contextlib import contextmanager
import html
import re
import sys
from types import SimpleNamespace
from typing import Any

import pytest
from textual.widgets import DataTable

from dimos.cli import theme
from dimos.cli.spy import core, run_spy
from dimos.cli.spy.core import SOURCE_FACTORIES, SpyKey, TransportSpy
from dimos.cli.spy.run_spy import (
    SpyApp,
    _format_gap,
    _parse_transports,
    lcm_only_argv,
    start_spy,
)


def test_parse_transports_default_is_none():
    assert _parse_transports([]) is None


def test_parse_transports_collects_repeated_flags():
    assert _parse_transports(["--transport", "lcm"]) == ["lcm"]
    assert _parse_transports(["--transport=zenoh"]) == ["zenoh"]
    assert _parse_transports(["--transport", "lcm", "--transport", "zenoh"]) == ["lcm", "zenoh"]


def test_parse_transports_rejects_unknown_transport():
    with pytest.raises(SystemExit, match="zneoh"):
        _parse_transports(["--transport", "zneoh"])


def test_parse_transports_error_lists_valid_choices():
    with pytest.raises(SystemExit, match="lcm"):
        _parse_transports(["--transport=nope"])


def test_parse_transports_rejects_unexpected_positional():
    # A stray positional must fail loudly, not be silently ignored.
    with pytest.raises(SystemExit, match="unexpected"):
        _parse_transports(["foo"])
    with pytest.raises(SystemExit, match="unexpected"):
        _parse_transports(["--transport", "lcm", "foo"])


def test_parse_transports_missing_value_errors():
    with pytest.raises(SystemExit, match="requires a transport name"):
        _parse_transports(["--transport"])


class _StubSource:
    def __init__(self, name: str = "zenoh") -> None:
        self.name = name
        self.started = False
        self.taps: list[Any] = []

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.started = False

    def tap(self, callback: Any) -> Any:
        self.taps.append(callback)
        return lambda: self.taps.remove(callback) if callback in self.taps else None

    def subscribe_decoded(self, topic: str, callback: Any) -> Any:
        raise NotImplementedError

    def emit(self, topic: str, nbytes: int) -> None:
        for cb in list(self.taps):
            cb(topic, nbytes)


@pytest.fixture
def spy_starter(request):
    """start_spy wrapper whose spies are stopped on teardown, even on failure.

    A factory (not a started spy) so each test can patch SOURCE_FACTORIES
    before construction happens.
    """

    def _start(transports: list[str] | None = None) -> TransportSpy:
        spy = start_spy(transports)
        request.addfinalizer(spy.stop)
        return spy

    return _start


def test_start_spy_default_skips_unavailable_backend(monkeypatch, spy_warnings, spy_starter):
    def unavailable():
        raise ImportError("lcm backend missing")

    created: list[_StubSource] = []

    def stub_factory() -> _StubSource:
        source = _StubSource()
        created.append(source)
        return source

    monkeypatch.setitem(SOURCE_FACTORIES, "lcm", unavailable)
    monkeypatch.setitem(SOURCE_FACTORIES, "zenoh", stub_factory)
    spy_starter()  # no --transport: degrades to the available backend
    assert [s.started for s in created] == [True]
    assert "lcm" in spy_warnings.text


def test_start_spy_default_skips_non_import_backend_failure(monkeypatch, spy_warnings, spy_starter):
    # Any construction failure (e.g. a native init error), not just ImportError,
    # must degrade rather than kill the default spy.
    def broken():
        raise RuntimeError("zenoh native init failed")

    created: list[_StubSource] = []

    def stub_factory() -> _StubSource:
        source = _StubSource()
        created.append(source)
        return source

    monkeypatch.setitem(SOURCE_FACTORIES, "lcm", broken)
    monkeypatch.setitem(SOURCE_FACTORIES, "zenoh", stub_factory)
    spy_starter()  # no --transport: degrades past the broken backend
    assert [s.started for s in created] == [True]
    assert "lcm" in spy_warnings.text and "native init failed" in spy_warnings.text


def test_start_spy_explicit_unavailable_transport_is_hard_error(monkeypatch):
    def unavailable():
        raise RuntimeError("zenoh backend missing")

    monkeypatch.setitem(SOURCE_FACTORIES, "zenoh", unavailable)
    with pytest.raises(RuntimeError, match="zenoh backend missing"):
        start_spy(transports=["zenoh"])


class _FailingStartSource(_StubSource):
    name = "zenoh"

    def start(self) -> None:
        raise RuntimeError("zenoh start failed")


def test_start_spy_default_survives_backend_start_failure(monkeypatch, spy_warnings, spy_starter):
    # A backend that constructs but dies during start() must not kill the
    # default spy — the survivor keeps running.
    survivors: list[_StubSource] = []

    def good_factory() -> _StubSource:
        source = _StubSource()
        source.name = "lcm"
        survivors.append(source)
        return source

    monkeypatch.setitem(SOURCE_FACTORIES, "lcm", good_factory)
    monkeypatch.setitem(SOURCE_FACTORIES, "zenoh", _FailingStartSource)
    spy_starter()  # default path: best-effort
    assert survivors and survivors[0].started
    assert "zenoh" in spy_warnings.text


def test_start_spy_explicit_start_failure_is_hard_error(monkeypatch):
    monkeypatch.setitem(SOURCE_FACTORIES, "zenoh", _FailingStartSource)
    with pytest.raises(RuntimeError, match="zenoh start failed"):
        start_spy(transports=["zenoh"])  # explicit: strict, no degrade


def test_lcm_only_argv_forwards_plain_args():
    assert lcm_only_argv([]) == ["spy", "--transport", "lcm"]
    assert lcm_only_argv(["--foo", "bar"]) == ["spy", "--transport", "lcm", "--foo", "bar"]


def test_lcm_only_argv_rejects_transport_override():
    with pytest.raises(SystemExit, match="LCM-only"):
        lcm_only_argv(["--transport", "zenoh"])
    with pytest.raises(SystemExit, match="LCM-only"):
        lcm_only_argv(["--transport=zenoh"])


def test_lcm_main_forwards_args_to_spy(monkeypatch):
    seen: list[str] = []
    monkeypatch.setattr(run_spy, "main", lambda: seen.extend(sys.argv))
    monkeypatch.setattr(sys, "argv", ["lcmspy", "--foo"])
    run_spy.lcm_main()
    assert seen == ["spy", "--transport", "lcm", "--foo"]


def test_lcm_main_rejects_transport_override(monkeypatch):
    monkeypatch.setattr(sys, "argv", ["lcmspy", "--transport", "zenoh"])
    with pytest.raises(SystemExit, match="LCM-only"):
        run_spy.lcm_main()


def _visible_lines(app: SpyApp) -> list[str]:
    """Rendered visible lines from Textual's SVG export, stripping box borders."""
    by_y: dict[str, list[str]] = {}
    for row_y, raw in re.findall(
        r'<text[^>]*y="([^"]+)"[^>]*>([^<]*)</text>', app.export_screenshot()
    ):
        txt = html.unescape(raw).replace("\xa0", " ").strip()
        if txt and txt[0] not in "┌─┐└┘│":
            by_y.setdefault(row_y, []).append(txt)
    return [
        " ".join(" ".join(by_y[row_y]).split())
        for row_y in sorted(by_y, key=float)
        if by_y[row_y] != ["SpyApp"]
    ]


def _has_row(lines: list[str], *tokens: str) -> bool:
    return any(all(tok in ln for tok in tokens) for ln in lines)


async def _refresh(app: SpyApp, pilot: Any) -> list[str]:
    app.refresh_table()
    await pilot.pause()
    return _visible_lines(app)


def _make_spy(
    request: pytest.FixtureRequest, transport: str, clock: Any = None
) -> tuple[TransportSpy, _StubSource]:
    src = _StubSource(transport)
    spy = TransportSpy(sources=[src], clock=clock)
    spy.start()
    request.addfinalizer(spy.stop)
    return spy, src


def _emit_at(
    src: _StubSource, now: list[float], topic: str, times: list[float], nbytes: int
) -> None:
    for ts in times:
        now[0] = ts
        src.emit(topic, nbytes)


def test_format_gap_units_and_rounding():
    got = [_format_gap(gap) for gap in (None, 0.0, 0.033, 0.9994, 0.9995, 1.5)]
    assert got == ["-", "0ms", "33ms", "999ms", "1.0s", "1.5s"]


async def test_spy_app_gap_and_age_lifecycle_visible_at_width_80(request):
    now = [0.0]
    spy, src = _make_spy(request, "lcm", clock=lambda: now[0])
    steady_times = [tick * 0.5 for tick in range(1, 11)]
    bursty_times = [tick * 0.5 for tick in range(1, 8)] + [5.0] * 3
    _emit_at(src, now, "/cam/steady#sensor_msgs.Image", steady_times, nbytes=100)
    _emit_at(src, now, "/cam/bursty#sensor_msgs.Image", bursty_times, nbytes=100)
    _emit_at(src, now, "/lidar/scan#sensor_msgs.PointCloud2", [0.5, 1.0, 1.5], nbytes=80)
    _emit_at(src, now, "/config/once#std_msgs.String", [4.5], nbytes=40)
    now[0] = 5.0

    app = SpyApp(spy)
    async with app.run_test(size=(80, 14)) as pilot:
        lines = await _refresh(app, pilot)
        table = app.query_one(DataTable)
        assert lines[0].startswith("Source Hz Max Gap Age Topic")
        assert _has_row(lines, "2.0 500ms 0.0s /cam/steady")
        assert _has_row(lines, "2.0 1.5s 0.0s /cam/bursty")
        assert _has_row(lines, "0.6 500ms 4s /lidar/scan")
        assert _has_row(lines, "0.2 - 0.5s /config/once")
        assert all(cell.style == theme.DIM for cell in table.get_row_at(2))

        # Refresh 2: bursty gap expires to 500ms; stale gap expires to '-' while Age grows.
        resumed_times = [tick * 0.5 for tick in range(11, 22)]
        _emit_at(src, now, "/cam/bursty#sensor_msgs.Image", resumed_times, nbytes=100)
        now[0] = 10.5
        lines2 = await _refresh(app, pilot)
        assert _has_row(lines2, "500ms 0.0s /cam/bursty")
        assert _has_row(lines2, "0.0 - 9s /lidar/scan")

        # Refresh 3: stale row resumes after 9.0 s pause -> un-dims, Age resets, Max Gap shows 9.0s.
        src.emit("/lidar/scan#sensor_msgs.PointCloud2", 80)
        assert _has_row(await _refresh(app, pilot), "9.0s 0.0s /lidar/scan")
        resumed = next(
            table.get_row_at(row_index)
            for row_index in range(table.row_count)
            if str(table.get_row_at(row_index)[4]) == "/lidar/scan"
        )
        assert resumed[2].style == theme.ACCENT


async def test_spy_app_single_and_paired_cameras_with_scroll_at_width_80(request):
    now = [0.0]
    spy, src = _make_spy(request, "zenoh", clock=lambda: now[0])
    pfx = "dimos-domains/dimos-01234567/"
    left = pfx + "left_wrist_image#sensor_msgs.Image"
    right = pfx + "right_wrist_image#sensor_msgs.Image"
    frame = 640 * 480 * 3

    # Start with only one wrist image plus metadata for both wrists: full side stays visible.
    for tick in range(1, 151):
        now[0] = tick / 30
        if tick <= 134:
            src.emit(right, frame)
        if tick % 30 == 0:
            for side in ("left", "right"):
                src.emit(f"{pfx}{side}_wrist_camera_info#sensor_msgs.CameraInfo", 320)
                src.emit(f"{pfx}{side}_wrist_tf#tf2_msgs.TFMessage", 220)
    for _ in range(16):
        src.emit(right, frame)

    app = SpyApp(spy)
    app.refresh_interval = 3600  # Only redraw when requested below.
    async with app.run_test(size=(80, 14)) as pilot:
        lines1 = await _refresh(app, pilot)
        assert _has_row(lines1, f"30.0 533ms 0.0s {pfx}right_wrist_image")

        # Add the other wrist steady (33ms) so it sorts first, then reorder right back on top.
        for tick in range(1, 152):
            now[0] = tick / 30
            src.emit(left, frame)
        now[0] = 151 / 30
        lines2 = await _refresh(app, pilot)
        assert f"33ms 0.0s {pfx}left_wrist_image" in lines2[1]
        assert f"533ms 0.0s {pfx}right_wrist_image" in lines2[2]

        for _ in range(2):
            src.emit(right, frame)
        lines3 = await _refresh(app, pilot)
        assert f"533ms 0.0s {pfx}right_wrist_image" in lines3[1]
        assert f"33ms 0.0s {pfx}left_wrist_image" in lines3[2]

        # Trailing columns (Type/BW/Total) are reachable via horizontal scroll and survive redraws.
        table = app.query_one(DataTable)
        target_x = table.max_scroll_x
        assert target_x > 0
        table.scroll_to(x=target_x, animate=False)
        await pilot.pause()
        for _ in range(2):
            vis = await _refresh(app, pilot)
            assert table.scroll_x == target_x and "Total" in vis[0]

        # Quiet cameras narrow the table. The first Left must work before another redraw.
        now[0] += 20
        await _refresh(app, pilot)
        edge = table.max_scroll_x
        assert 0 < edge < target_x and table.scroll_x == edge
        await pilot.press("left")
        await pilot.wait_for_scheduled_animations()
        assert table.scroll_x == edge - 1


async def test_spy_app_keeps_scrolling_through_redraw(request: pytest.FixtureRequest) -> None:
    spy, src = _make_spy(request, "zenoh")
    for camera_index in range(30):
        src.emit(f"dimos-domains/dimos-01234567/camera_{camera_index}#sensor_msgs.Image", 100)

    app = SpyApp(spy)
    async with app.run_test(size=(80, 10)) as pilot:
        app.animation_level = "full"
        await _refresh(app, pilot)
        table = app.query_one(DataTable)
        table.scroll_to(y=1, animate=False, immediate=True)

        # Run both key actions around a redraw before yielding to the next frame.
        table.action_page_down()
        target_y = table.scroll_target_y
        assert table.scroll_y < target_y
        app.refresh_table()
        assert table.scroll_y == 1
        table.action_cursor_right()
        await pilot.wait_for_scheduled_animations()
        assert table.scroll_y == target_y
        assert table.scroll_x > 0


async def test_spy_app_two_domains_same_basename_visible_at_width_80(request):
    now = [0.0]
    spy, src = _make_spy(request, "zenoh", clock=lambda: now[0])
    d1 = "dimos-domains/dimos-01234567/color_image"
    d2 = "dimos-domains/dimos-12345678/color_image"
    _emit_at(src, now, f"{d1}#sensor_msgs.Image", [0.5, 1.0, 1.5], nbytes=500)
    _emit_at(src, now, f"{d2}#sensor_msgs.Image", [0.5, 2.0], nbytes=500)
    now[0] = 2.0

    app = SpyApp(spy)
    async with app.run_test(size=(80, 10)) as pilot:
        lines = await _refresh(app, pilot)
        assert _has_row(lines, f"500ms 0.5s {d1}") and _has_row(lines, f"1.5s 0.0s {d2}")


async def test_spy_app_uses_one_cutoff_per_redraw(request: pytest.FixtureRequest) -> None:
    # At 10s the 5s gap still counts and the last arrival is exactly 3s old.
    times = iter([0.0, 0.0, 5.0, 5.0, 7.0, 7.0, 10.0])
    spy, src = _make_spy(request, "lcm", clock=lambda: next(times, 10.001))
    app = SpyApp(spy)
    async with app.run_test():
        for _ in range(3):
            src.emit("/left", 100)
            src.emit("/right", 100)

        table = app.query_one(DataTable)
        for expected, style in [
            (["0.4", "5.0s", "3.0s"], theme.ACCENT),
            (["0.2", "2.0s", "3s"], theme.DIM),
        ]:
            app.refresh_table()
            for index in range(2):
                row = table.get_row_at(index)
                assert [str(cell) for cell in row[1:4]] == expected
                assert row[3].style == style


async def test_spy_app_arrival_before_row_lock(
    monkeypatch: pytest.MonkeyPatch, request: pytest.FixtureRequest
) -> None:
    now = [0.0]
    spy, src = _make_spy(request, "lcm", clock=lambda: now[0])
    src.emit("/idle", 25)
    src.emit("/scan", 50)
    _emit_at(src, now, "/idle", [5.0], nbytes=25)
    stats = spy.snapshot()[SpyKey("lcm", "/scan")]
    lock = stats._lock

    @contextmanager
    def arrival_before_lock() -> Iterator[None]:
        stats._lock = lock  # The callback takes the real lock first.
        _emit_at(src, now, "/scan", [10.0], nbytes=100)
        now[0] = 10.5
        with lock:
            yield
        now[0] = 16.0  # Rendering later must not change this reading's age.

    app = SpyApp(spy)
    async with app.run_test():
        now[0] = 9.5
        monkeypatch.setattr(stats, "_lock", arrival_before_lock())
        app.refresh_table()
        table = app.query_one(DataTable)
        row = [str(cell) for cell in table.get_row_at(0)]
        assert row[1:4] == ["0.2", "10.0s", "0.5s"]
        assert row[-2:] == ["20.0B/s", "150.0B"]
        # The same cutoff must expire the gap on the topic read before /scan.
        assert str(table.get_row_at(1)[2]) == "-"


async def test_spy_app_counts_suspend_in_age_and_gap(
    monkeypatch: pytest.MonkeyPatch, request: pytest.FixtureRequest
) -> None:
    boot_time = {7: 50.0}
    clocks = SimpleNamespace(
        time=lambda: 1_700_000_000.0,
        monotonic=lambda: 10.0,
        CLOCK_BOOTTIME=7,
        clock_gettime=boot_time.__getitem__,
    )
    monkeypatch.setattr(core, "time", clocks)
    spy, src = _make_spy(request, "zenoh")
    src.emit("/scan", 100)
    boot_time[7] += 20.0

    app = SpyApp(spy)
    async with app.run_test() as pilot:
        assert _has_row(await _refresh(app, pilot), "0.0 - 20s /scan")
        src.emit("/scan", 100)
        assert _has_row(await _refresh(app, pilot), "0.2 20.0s 0.0s /scan")
        assert spy.totals.last_seen == 1_700_000_020.0


async def test_spy_app_resists_wall_clock_rollback_deterministically(monkeypatch, request):
    wall, mono = [1_700_000_200.0], [10.0]
    # Control both clocks local to spy.core, leaving asyncio's event-loop clock intact.
    monkeypatch.setattr(
        core, "time", SimpleNamespace(time=lambda: wall[0], monotonic=lambda: mono[0])
    )
    spy, src = _make_spy(request, "zenoh")
    src.emit("/odom#nav_msgs.Odometry", 120)
    wall[0], mono[0] = 1_700_000_170.0, 10.5  # -30 s wall rollback, +0.5 s monotonic
    src.emit("/odom#nav_msgs.Odometry", 120)
    mono[0] = 10.7  # exact 0.2 s elapsed age

    app = SpyApp(spy)
    async with app.run_test(size=(80, 14)) as pilot:
        lines = await _refresh(app, pilot)
        assert app.query_one(DataTable).max_scroll_x == 0
        assert _has_row(lines, "zenoh 0.4 500ms 0.2s /odom nav_msgs.Odometry")

        mono[0] = 14.0  # exact 3.5 s elapsed -> stale 4s Age on second refresh
        assert _has_row(await _refresh(app, pilot), "zenoh 0.4 500ms 4s /odom nav_msgs.Odometry")
        assert (
            spy.snapshot()[SpyKey("zenoh", "/odom#nav_msgs.Odometry")].last_seen == 1_700_000_200.5
        )
