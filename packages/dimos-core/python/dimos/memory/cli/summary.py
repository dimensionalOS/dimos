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
    uv run dimos mem summary <dataset>
"""

from __future__ import annotations

from datetime import datetime, timezone
from itertools import pairwise
from math import log
from pathlib import Path
from typing import TYPE_CHECKING, Annotated, Any

import typer

from dimos.utils.colors import HEAT_GRADIENT_ANSI256
from dimos.utils.human import human_bytes

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

    from rich.table import Table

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


def _print_table(table: Table, *, dropped: int | None = None) -> None:
    from rich.console import Console

    console = Console()
    if not console.is_terminal:  # piped: don't squeeze the table into the 80-col default
        console = Console(width=250)
    console.print(table)
    if dropped is not None:
        console.print(f"Recorder dropped {dropped:,} message{'s' if dropped != 1 else ''}")


def _timing_table(path: Path) -> Table:
    from rich.table import Table
    from rich.text import Text

    from dimos.memory.cli.dataset import open_store
    from dimos.memory.errors import InvalidDatasetError

    if path.suffix not in {".db", ".mcap"} or not path.is_file():
        raise InvalidDatasetError("--timing requires a local .db or .mcap file")

    # Keep MCAP nanoseconds as integers until after subtraction, even at epoch scale.
    rows: Mapping[str, tuple[str, Sequence[float]]]
    if path.suffix == ".mcap":
        from dimos.memory.store.mcap import (
            InvalidMcapError,
            McapStore,
            MissingMcapSummaryError,
            unindexed_observation_times_ns,
        )

        try:
            store = open_store(path)
        except MissingMcapSummaryError:
            rows = unindexed_observation_times_ns(str(path))
        except ValueError as exc:
            raise InvalidMcapError(f"Cannot read timing from {path}: {exc}") from exc
        else:
            with store:
                assert isinstance(store, McapStore)
                rows = store.observation_times_ns()
        scale = 10**9
    else:
        from dimos.memory.store.sqlite import SqliteStore

        rows = {name: ("ts", ts) for name, ts in SqliteStore.read_observation_times(path).items()}
        scale = 1

    def seconds(delta: float) -> str:
        return f"{delta / scale:.9f}".rstrip("0").rstrip(".")

    origin = min((ts[0] for _, ts in rows.values() if ts), default=0)
    table = Table(
        title="Largest gaps between adjacent observations",
        caption="Offsets start at the earliest observation across all streams.",
        collapse_padding=True,
        pad_edge=False,
    )
    table.add_column("Stream", style="cyan", overflow="fold", min_width=8)
    table.add_column("Clock", overflow="fold")
    for column in ("Items", "Hz", "Gap (s)", "Start (s)", "End (s)"):
        table.add_column(column, justify="right", no_wrap=True)
    for name, (clock, ts) in rows.items():
        items = f"{len(ts):,}"
        if len(ts) < 2:
            table.add_row(Text(name), clock, items, "—", "—", "—", "—")
            continue
        # max keeps the earliest pair on ties.
        start, end = max(pairwise(ts), key=lambda pair: pair[1] - pair[0])
        span = ts[-1] - ts[0]
        hz = f"{(len(ts) - 1) * scale / span:.1f}" if span else "—"
        table.add_row(
            Text(name),
            clock,
            items,
            hz,
            seconds(end - start),
            seconds(start - origin),
            seconds(end - origin),
        )
    return table


def main(
    dataset: str = typer.Argument(
        ...,
        help=(
            "Dataset .db/.mcap: path, data reference, cwd/data name, recording folder, or downloaded name. "
            "Upload ID prefixes match only the first 8 characters stored in download filenames."
        ),
    ),
    timing: Annotated[
        bool,
        typer.Option(
            "--timing", help="Show each stream's largest gap in a local .db or .mcap file."
        ),
    ] = False,
) -> None:
    """Print per-stream counts, time ranges, and payload sizes for a recorded dataset."""
    from dimos.memory.cli.dataset import AmbiguousDatasetError, open_store, resolve_dataset
    from dimos.memory.errors import InvalidDatasetError

    try:
        if timing:
            _print_table(_timing_table(Path(dataset)))
            return
        path = resolve_dataset(dataset)
        store = open_store(path, read_only=True)
    except (FileNotFoundError, AmbiguousDatasetError, InvalidDatasetError) as exc:
        raise typer.BadParameter(str(exc), param_hint="DATASET") from exc

    from rich.progress import Progress
    from rich.table import Table

    rows: list[tuple[str, int, float | None, float | None, int | None, str, int]] = []
    skipped: list[str] = []
    dropped = None
    with store, Progress(transient=True) as prog:
        if path.suffix == ".mcap":
            from dimos.memory.store.mcap import McapStore

            assert isinstance(store, McapStore)
            dropped = store.recorder_drops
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

    _print_table(table, dropped=dropped)
    for line in skipped:
        typer.echo(line)


if __name__ == "__main__":
    typer.run(main)
