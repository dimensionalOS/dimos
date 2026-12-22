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

"""Print a per-stream summary table for a recorded dataset.

Usage:
    uv run dimos mem summary <dataset> [--timing]
"""

from __future__ import annotations

from datetime import datetime, timezone
from itertools import pairwise
from math import log
from typing import TYPE_CHECKING, Annotated, Any

import typer

from dimos.utils.colors import HEAT_GRADIENT_ANSI256
from dimos.utils.human import human_bytes

if TYPE_CHECKING:
    from collections.abc import Iterable
    from pathlib import Path

    from dimos.memory.stream import Stream

# Heavy dimos imports (memory store → codecs, msgs) and rich are deferred into
# the function bodies so that `dimos --help` — which imports this module just to
# register the `mem summary` command — stays fast. See test_cli_startup.py.


def _shade(value: float, lo: float, hi: float) -> str:
    """Rich style for ``value`` relative to [lo, hi], log-scaled (columns span decades)."""
    if value <= 0:
        return "dim"
    t = 0.5 if hi <= lo else (log(value) - log(lo)) / (log(hi) - log(lo))
    return f"color({HEAT_GRADIENT_ANSI256[round(t * (len(HEAT_GRADIENT_ANSI256) - 1))]})"


def _heat(text: str, value: float, column: list[float]) -> str:
    """Wrap ``text`` in rich markup colored by ``value``'s rank within ``column``."""
    positive = [v for v in column if v > 0]
    lo, hi = (min(positive), max(positive)) if positive else (0.0, 0.0)
    return f"[{_shade(value, lo, hi)}]{text}[/]"


def _type_name(t: type | None) -> str:
    """ROS-style ``pkg.Msg`` for message types, bare class name otherwise."""
    if t is None:
        return "—"
    return getattr(t, "msg_name", None) or t.__qualname__


def _largest_gap(ordered: Iterable[float]) -> float | None:
    return max((end - start for start, end in pairwise(ordered)), default=None)


def _mcap_timing(path: Path) -> tuple[dict[str, float | None], int | None]:
    """Read the data section once, keeping only observation times per original topic."""
    from mcap.records import Channel, DataEnd, Message, Metadata
    from mcap.stream_reader import StreamReader

    channels: dict[int, Channel] = {}
    times: dict[str, list[int]] = {}
    drops = None
    with path.open("rb") as source:
        for record in StreamReader(source).records:
            if isinstance(record, DataEnd):
                break
            if isinstance(record, Channel):
                channels[record.id] = record
                times.setdefault(record.topic, [])
            elif isinstance(record, Message):
                channel = channels[record.channel_id]
                published = channel.metadata.get("dimos.observation_time") == "publish_time"
                times[channel.topic].append(record.publish_time if published else record.log_time)
            elif isinstance(record, Metadata) and record.name == "dimos.recorder":
                value = record.metadata.get("dropped", "")
                if value.isascii() and value.isdecimal():
                    drops = int(value)

    gaps: dict[str, float | None] = {}
    for topic, stamps in times.items():
        # Late arrivals can split a gap. Subtract integer nanoseconds before converting.
        stamps.sort()
        gap = _largest_gap(stamps)
        gaps[topic] = None if gap is None else gap / 10**9
    return gaps, drops


def _sqlite_gaps(path: Path) -> dict[str, float | None]:
    from contextlib import closing
    import sqlite3

    # Immutable mode avoids creating sidecars but cannot see uncheckpointed rows.
    path = path.resolve()
    wal = path.with_name(path.name + "-wal")
    if wal.exists() and wal.stat().st_size:
        raise ValueError("Checkpoint the recording before reading timing")
    gaps = {}
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)) as database:
        for (name,) in database.execute("SELECT name FROM _streams"):
            table = name.replace('"', '""')
            rows = database.execute(f'SELECT ts FROM "{table}" ORDER BY ts')
            gaps[name] = _largest_gap(row[0] for row in rows)
    return gaps


def _print_timing(path: Path) -> None:
    from dimos.memory.errors import InvalidDatasetError

    try:
        if path.suffix == ".mcap":
            gaps, drops = _mcap_timing(path)
        elif path.suffix == ".db":
            gaps, drops = _sqlite_gaps(path), None
        else:
            raise ValueError("expected a .db or .mcap recording")
    except Exception as exc:
        raise InvalidDatasetError(f"Cannot read timing from {path}: {exc}") from exc

    typer.echo("Stream\tLargest gap (s)")
    for name, gap in sorted(gaps.items()):
        seconds = "unavailable" if gap is None else f"{gap:.9f}".rstrip("0").rstrip(".")
        typer.echo(f"{name}\t{seconds}")
    typer.echo(f"\nRecorder queue drops\t{drops if drops is not None else 'unrecorded'}")


def main(
    dataset: str = typer.Argument(
        ...,
        help=(
            "Dataset .db/.mcap: path, data reference, cwd/data name, recording folder, or downloaded name. "
            "Upload ID prefixes match only the first 8 characters stored in download filenames."
        ),
    ),
    timing: Annotated[
        bool, typer.Option("--timing", help="Scan for largest gaps and recorder queue drops.")
    ] = False,
) -> None:
    """Print per-stream counts, time ranges, and payload sizes for a recorded dataset."""
    from dimos.memory.cli.dataset import AmbiguousDatasetError, resolve_dataset
    from dimos.memory.errors import InvalidDatasetError

    try:
        path = resolve_dataset(dataset)
        if timing:
            _print_timing(path)
            return

        from dimos.memory.cli.dataset import open_store

        store = open_store(path, read_only=True)
    except (FileNotFoundError, AmbiguousDatasetError, InvalidDatasetError) as exc:
        raise typer.BadParameter(str(exc), param_hint="DATASET") from exc

    from rich.console import Console
    from rich.progress import Progress
    from rich.table import Table

    rows: list[tuple[str, int, float | None, float | None, int | None, str, int]] = []
    skipped: list[str] = []
    with store, Progress(transient=True) as prog:
        names = store.list_streams()
        poses = store.pose_counts()
        raw = store.raw_schemas()
        task = prog.add_task("scanning", total=len(names))
        for name in names:
            prog.update(task, description=name)
            try:
                stream: Stream[Any] = store.stream(name)
            except (ImportError, AttributeError) as exc:
                # A recording names its types by module, and their package may not be installed.
                skipped.append(f"  skip {name}: payload type unavailable ({exc})")
                prog.advance(task)
                continue
            n = stream.count()
            t0, t1 = stream.get_time_range() if n else (None, None)
            type_name = (
                f"bytes (raw: {raw[name] or '?'})" if name in raw else _type_name(stream.data_type)
            )
            rows.append((name, n, t0, t1, stream.size_bytes(), type_name, poses[name]))
            prog.advance(task)
    rows.sort(key=lambda r: (r[4] or 0, r[1]), reverse=True)

    table = Table(title=path.name)
    table.add_column("Stream", style="cyan")
    table.add_column("Type", style="magenta")
    table.add_column("Items", justify="right")
    table.add_column("Poses", justify="right")
    table.add_column("Hz", justify="right")
    table.add_column("Start (UTC)")
    table.add_column("Duration", justify="right")
    table.add_column("Size", justify="right")

    def hz(n: int, t0: float | None, t1: float | None) -> float:
        return (n - 1) / (t1 - t0) if t0 is not None and t1 is not None and t1 > t0 else 0.0

    items_col = [float(r[1]) for r in rows]
    hz_col = [hz(r[1], r[2], r[3]) for r in rows]
    sizes = [r[4] for r in rows if r[4] is not None]
    size_col = [float(s) for s in sizes]

    for name, n, t0, t1, size, type_name, posed in rows:
        dur = t1 - t0 if t0 is not None and t1 is not None else None
        rate = hz(n, t0, t1)
        table.add_row(
            name,
            type_name,
            _heat(f"{n:,}", n, items_col),
            f"{posed:,}" if posed else "—",
            _heat(f"{rate:.1f}", rate, hz_col) if rate > 0 else "—",
            datetime.fromtimestamp(t0, tz=timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
            if t0 is not None
            else "—",
            f"{dur:.1f}s" if dur is not None else "—",
            _heat(human_bytes(size), size, size_col) if size is not None else "—",
        )
    table.add_section()
    table.add_row(
        "total",
        "",
        f"{sum(r[1] for r in rows):,}",
        "",
        "",
        "",
        "",
        human_bytes(sum(sizes)) if sizes else "—",
    )

    console = Console()
    if not console.is_terminal:  # piped: don't squeeze the table into the 80-col default
        console = Console(width=250)
    console.print(table)
    for line in skipped:
        typer.echo(line)


if __name__ == "__main__":
    typer.run(main)
