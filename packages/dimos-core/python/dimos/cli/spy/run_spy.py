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

"""`dimos spy` TUI: live table of all topics across all pubsub transports.

Textual app (DataTable, 0.5s refresh, theme colors, 'q' to quit). One row per
(transport, topic) from TransportSpy.window_snapshot():

    Source | Hz | Max Gap | Age | Topic | Type | BW | Total

- Source, Hz, Max Gap, Age, and the full Topic stay visible first; remaining
  columns scroll horizontally without losing scroll position on redraw.
- Topic/Type come from split_type_suffix(); rows sort by total traffic.
- Max Gap is the largest completed inter-arrival interval whose completing
  arrival falls in the 5s rolling stats window ('-' until an interval completes).
- Age is seconds since TopicStats.last_seen (liveness: dims/greys out stale rows).
- `--transport lcm --transport zenoh` (repeatable) filters sources; default all.
- LCM system config warning: call lcmservice.autoconf(check_only=True) before
  entering raw TUI mode.
"""

from __future__ import annotations

import sys
from typing import Any

from rich.text import Text
from textual.app import App, ComposeResult
from textual.color import Color
from textual.widgets import DataTable

from dimos.cli import theme
from dimos.cli.spy.core import (
    SOURCE_FACTORIES,
    SpyKey,
    TransportSpy,
    WindowStats,
    default_sources,
    split_type_suffix,
    validate_transport_names,
)
from dimos.utils.human import human_bytes

# Rows older than this (seconds since last message) render dimmed as "stale".
STALE_AGE = 3.0
# Window for freq / bandwidth readouts.
STAT_WINDOW = 5.0
# Values at which the freq / bandwidth cell colors saturate.
FREQ_GRADIENT_MAX_HZ = 10.0
BANDWIDTH_GRADIENT_MAX_BPS = 3 * 1024
# Switch from milliseconds to seconds before rounding would display "1000ms".
_GAP_MS_CUTOFF_S = 0.9995
_COLUMNS = ("Source", "Hz", "Max Gap", "Age", "Topic", "Type", "BW", "Total")


def _format_gap(gap: float | None) -> str:
    """Format a completed inter-arrival gap in seconds, or '-' when unavailable."""
    if gap is None:
        return "-"
    clamped = max(0.0, gap)
    if clamped < _GAP_MS_CUTOFF_S:
        return f"{clamped * 1000:.0f}ms"
    return f"{clamped:.1f}s"


def gradient(max_value: float, value: float) -> str:
    """Gradient from cyan (low) to yellow (high) using DimOS theme colors."""
    ratio = min(value / max_value, 1.0) if max_value else 0.0
    cyan = Color.parse(theme.CYAN)
    yellow = Color.parse(theme.YELLOW)
    return cyan.blend(yellow, ratio).hex


def topic_text(base: str) -> Text:
    """Format a base topic name with DimOS theme colors."""
    if base[:4] == "/rpc":
        return Text(base[:4], style=theme.BLUE) + Text(base[4:], style=theme.BRIGHT_WHITE)
    return Text(base, style=theme.BRIGHT_WHITE)


def _parse_transports(argv: list[str]) -> list[str] | None:
    """Parse repeated --transport flags; None means all default sources.

    `dimos spy` accepts only `--transport <name>` (repeatable). Any other token
    — a stray positional or unknown flag — is rejected with a clear error rather
    than silently ignored.
    """
    transports: list[str] = []
    extra: list[str] = []
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == "--transport":
            i += 1
            if i < len(argv):
                transports.append(argv[i])
            else:
                raise SystemExit("Error: --transport requires a transport name")
        elif arg.startswith("--transport="):
            transports.append(arg.split("=", 1)[1])
        else:
            extra.append(arg)
        i += 1
    if extra:
        raise SystemExit(
            f"Error: unexpected argument(s) {', '.join(extra)} — "
            "`dimos spy` accepts only --transport <name> (repeatable)."
        )
    try:
        validate_transport_names(transports)
    except ValueError as exc:
        raise SystemExit(f"Error: {exc}") from None
    return transports or None


class SpyApp(App[None]):
    """A real-time dashboard for all-transport pubsub traffic using Textual."""

    CSS_PATH = "../dimos.tcss"

    CSS = f"""
    Screen {{
        layout: vertical;
        background: {theme.BACKGROUND};
    }}
    DataTable {{
        height: 2fr;
        width: 1fr;
        border: solid {theme.BORDER};
        background: {theme.BG};
        scrollbar-size: 0 0;
    }}
    DataTable > .datatable--header {{
        color: {theme.ACCENT};
        background: transparent;
    }}
    """

    refresh_interval: float = 0.5  # seconds

    BINDINGS = [
        ("q", "quit"),
        ("ctrl+c", "quit"),
    ]

    def __init__(self, spy: TransportSpy, **kwargs: Any) -> None:
        """spy: an already-started TransportSpy; the caller owns its lifecycle."""
        super().__init__(**kwargs)
        self.spy = spy
        self.table: DataTable[Text] | None = None

    def compose(self) -> ComposeResult:
        self.table = DataTable(cursor_type="none")
        for col in _COLUMNS:
            self.table.add_column(col)
        yield self.table

    def on_mount(self) -> None:
        self.set_interval(self.refresh_interval, self.refresh_table)

    def refresh_table(self) -> None:
        table = self.table
        if table is None:
            return
        rows: list[tuple[SpyKey, WindowStats]] = sorted(
            self.spy.window_snapshot(STAT_WINDOW).items(),
            key=lambda kv: kv[1].total_bytes,
            reverse=True,
        )
        # Rebuild columns so widths track current rows instead of sticking at historical maxima.
        # clear() resets both offsets and targets. Restore them without cancelling animations.
        scroll_x, scroll_y = table.scroll_x, table.scroll_y
        target_x, target_y = table.scroll_target_x, table.scroll_target_y
        table.clear(columns=True)
        table.scroll_x, table.scroll_y = scroll_x, scroll_y
        table.scroll_target_x, table.scroll_target_y = target_x, target_y
        for col in _COLUMNS:
            table.add_column(col)

        for key, stats in rows:
            base, msg_type = split_type_suffix(key.topic)
            freq = stats.freq
            bps = stats.bytes_per_sec
            gap_str = _format_gap(stats.max_gap)
            bw_str = f"{human_bytes(bps, concise=True, decimals=1)}/s"
            total_str = human_bytes(stats.total_bytes, concise=True, decimals=1)
            age = stats.age

            if age is not None and age > STALE_AGE:
                # Liveness: dim the whole row for topics gone quiet.
                table.add_row(
                    Text(key.transport, style=theme.DIM),
                    Text(f"{freq:.1f}", style=theme.DIM),
                    Text(gap_str, style=theme.DIM),
                    Text(f"{age:.0f}s", style=theme.DIM),
                    Text(base, style=theme.DIM),
                    Text(msg_type or "", style=theme.DIM),
                    Text(bw_str, style=theme.DIM),
                    Text(total_str, style=theme.DIM),
                )
                continue

            age_str = f"{age:.1f}s" if age is not None else "-"
            table.add_row(
                Text(key.transport, style=theme.BLUE),
                Text(f"{freq:.1f}", style=gradient(FREQ_GRADIENT_MAX_HZ, freq)),
                Text(gap_str, style=theme.ACCENT),
                Text(age_str, style=theme.ACCENT),
                topic_text(base),
                Text(msg_type or "", style=theme.BLUE),
                Text(bw_str, style=gradient(BANDWIDTH_GRADIENT_MAX_BPS, bps)),
                Text(total_str),
            )

        def clamp_horizontal_target() -> None:
            # Layout clamps scroll_x when columns shrink, but Left uses the live target.
            if table.scroll_target_x > table.max_scroll_x:
                table.scroll_target_x = table.max_scroll_x

        table.call_after_refresh(clamp_horizontal_target)


def start_spy(transports: list[str] | None = None) -> TransportSpy:
    """Build sources for the requested transports and start a TransportSpy.

    Runs before the TUI enters raw mode, so autoconf and degrade warnings
    print to a normal terminal. transports=None means every available
    transport, best-effort: a backend that fails to construct or start is
    skipped with a warning so the spy still shows the others. An explicit
    transport list is strict: unknown names and construction/start failures
    are hard errors.
    """
    if transports is None:
        sources = default_sources()
    else:
        validate_transport_names(transports)
        # Construct only the requested sources: a filtered-out transport is
        # never imported or instantiated, and an unavailable one that was
        # explicitly requested stays a hard error.
        sources = [SOURCE_FACTORIES[name]() for name in transports]
    # Warn about missing system config before entering TUI raw mode (LCM only).
    if any(s.name == "lcm" for s in sources):
        from dimos.protocol.service.lcmservice import autoconf

        autoconf(check_only=True)
    spy = TransportSpy(sources=sources)
    spy.start(best_effort=transports is None)
    return spy


def main() -> None:
    """Entry point for `dimos spy` (argv: --transport filters)."""
    spy = start_spy(_parse_transports(sys.argv[1:]))
    try:
        SpyApp(spy).run()
    finally:
        spy.stop()


def lcm_only_argv(args: list[str]) -> list[str]:
    """Build the `spy` argv for the LCM-only entry points (`lcmspy` / `dimos lcmspy`).

    Rejects an explicit --transport override (these entry points can't choose
    transports); all other args pass through to `spy`.
    """
    if any(a == "--transport" or a.startswith("--transport=") for a in args):
        raise SystemExit(
            "Error: lcmspy is LCM-only; use `dimos spy --transport ...` to choose transports."
        )
    return ["spy", "--transport", "lcm", *args]


def lcm_main() -> None:
    """`lcmspy` console-script shim: the spy over the LCM source only."""
    sys.argv = lcm_only_argv(sys.argv[1:])
    main()


if __name__ == "__main__":
    main()
