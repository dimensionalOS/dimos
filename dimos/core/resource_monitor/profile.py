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

"""`dimos profile`: measure the workers of a running stack and suggest each module's cpu_request.

The share of time a worker holds its GIL comes from py-spy, which reads the GIL holder
from outside the process. The rest comes from the resource stats of a `--dtop` run.
"""

from __future__ import annotations

from collections import Counter
import importlib
from itertools import pairwise
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import time
from typing import Any

import typer

from dimos.core.resource_monitor.logger import RESOURCE_STATS_TOPIC
from dimos.core.run_registry import get_most_recent
from dimos.core.transport_factory import make_transport
from dimos.robot.all_blueprints import all_modules
from dimos.utils.executable import find_executable

# A declared cpu_request is for the slowest supported machine, a Jetson. A share measured
# on a dev desktop is multiplied by this. Provisional: not measured on a Jetson yet.
JETSON_SLOWDOWN = 3.0

_REQUEST_STEPS = (0.05, 0.1, 0.25, 0.5)
# A module that makes a neighbor wait this long for the GIL needs a worker of its own.
_DEDICATED_WAKEUP_P99_MS = 20.0
_SAMPLE_RATE = 100
# Compare windows of equal length, including one ending at the last sample.
_CHUNK_SECONDS = 10
_STATS_TIMEOUT = 5.0

Row = dict[str, Any]


def suggest_request(gil_peak: float, wakeup_p99_ms: float, scale: float) -> float | None:
    """The cpu_request for a measured module, or None when it needs a dedicated worker."""
    scaled = gil_peak * scale
    if scaled > _REQUEST_STEPS[-1] or wakeup_p99_ms > _DEDICATED_WAKEUP_P99_MS:
        return None
    return next(step for step in _REQUEST_STEPS if scaled <= step)


def count_gil_samples(recording: dict[str, Any]) -> Counter[int]:
    """Count samples across the threads of each process in a py-spy speedscope recording."""
    samples: Counter[int] = Counter()
    for thread in recording["profiles"]:
        # With --subprocesses each thread is named 'Process <pid> Thread <tid> "<name>"'.
        pid = int(thread["name"].split(maxsplit=2)[1])
        samples[pid] += len(thread["samples"])
    return samples


def summarize(
    initial: dict[str, Any], messages: list[dict[str, Any]], gil: dict[int, tuple[float, float]]
) -> list[Row]:
    """One row per worker. Only attribute GIL use to a module present throughout."""
    initial_modules = {w["pid"]: w["modules"] for w in initial["workers"] if w["alive"]}
    by_pid: dict[int, list[dict[str, Any]]] = {}
    for message in messages:
        for worker in message["workers"]:
            if worker["alive"]:
                by_pid.setdefault(worker["pid"], []).append(worker)
    rows = []
    for pid, stats in by_pid.items():
        cpu = sorted(s["cpu_percent"] for s in stats)
        wakeup_p99 = sorted(s["wakeup_p99_ms"] or 0.0 for s in stats)
        changed = len(stats) != len(messages) or any(
            s["modules"] != initial_modules.get(pid) for s in stats
        )
        share, peak = gil.get(pid, (0.0, 0.0))
        rows.append(
            {
                "modules": stats[-1]["modules"],
                "membership_changed": changed,
                "dedicated": stats[-1]["dedicated"],
                "cpu_request": stats[-1]["cpu_requested"],
                "gil_share": share,
                "gil_peak": peak,
                "cpu_percent_mean": sum(cpu) / len(cpu),
                "cpu_percent_p95": cpu[int(0.95 * (len(cpu) - 1))],
                "pss_mb": max(s["pss"] for s in stats) / 1048576,
                # The probe reports its p99 over five seconds. The median report is not
                # moved by one long wait, which the max shows.
                "wakeup_p99_ms": wakeup_p99[len(wakeup_p99) // 2],
                "wakeup_max_ms": max(s["wakeup_max_ms"] or 0.0 for s in stats),
            }
        )
    return sorted(rows, key=lambda row: -row["gil_peak"])


def _single_module(row: Row) -> str | None:
    if len(row["modules"]) == 1 and not row.get("membership_changed"):
        return str(row["modules"][0])
    return None


def is_off(row: Row, scale: float) -> bool:
    """The module's request is more than 2x off the one its measurement suggests."""
    if row["dedicated"] or _single_module(row) is None:
        return False
    suggested = suggest_request(row["gil_peak"], row["wakeup_p99_ms"], scale)
    return suggested is None or not suggested / 2 <= row["cpu_request"] <= suggested * 2


def _declared(row: Row) -> Row | None:
    """The row with what its module's class declares in this checkout."""
    name = _single_module(row)
    if name is None:
        return None
    for path in all_modules.values():
        module_path, _, class_name = path.rpartition(".")
        if class_name == name:
            try:
                cls = getattr(importlib.import_module(module_path), name)
                return {**row, "cpu_request": cls.cpu_request, "dedicated": cls.dedicated_worker}
            except Exception as exc:
                # Optional SDKs can also raise runtime or linker errors at import time.
                typer.echo(f"Skipping {name}: cannot load its declaration ({exc}).", err=True)
                return None
    typer.echo(f"Skipping {name}: no declaration in the local module registry.", err=True)
    return None


def _print(rows: list[Row], scale: float) -> None:
    lines = [
        (
            "Modules",
            "GIL",
            "GIL peak",
            "CPU mean",
            "CPU p95",
            "PSS",
            "Wake-up p99",
            "max",
            "Request",
            "Suggested",
        )
    ]
    for row in rows:
        suggested = suggest_request(row["gil_peak"], row["wakeup_p99_ms"], scale)
        lines.append(
            (
                ", ".join(row["modules"])
                + (" (dedicated)" if row["dedicated"] else "")
                + (" (membership changed)" if row.get("membership_changed") else ""),
                f"{row['gil_share']:.3f}",
                f"{row['gil_peak']:.3f}",
                f"{row['cpu_percent_mean']:.0f}%",
                f"{row['cpu_percent_p95']:.0f}%",
                f"{row['pss_mb']:.0f} MB",
                f"{row['wakeup_p99_ms']:.1f} ms",
                f"{row['wakeup_max_ms']:.1f} ms",
                f"{row['cpu_request']:.2f}",
                # The share of a worker cannot be split between its modules.
                "-"
                if _single_module(row) is None
                else "dedicated"
                if suggested is None
                else f"{suggested:.2f}",
            )
        )
    widths = [max(len(line[i]) for line in lines) for i in range(len(lines[0]))]
    for name, *cells in lines:
        typer.echo(
            "  ".join(
                [
                    name.ljust(widths[0]),
                    *(c.rjust(w) for c, w in zip(cells, widths[1:], strict=True)),
                ]
            )
        )


def _record_gil(py_spy: str, pid: int, seconds: int) -> Counter[int]:
    """Sample the GIL of a process and its children with py-spy."""
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "gil.json"
        result = subprocess.run(
            [
                py_spy,
                "record",
                "--gil",
                "--subprocesses",
                # Do not pause the stack for each sample. Only the GIL holder matters here.
                "--nonblocking",
                "--format=speedscope",
                f"--rate={_SAMPLE_RATE}",
                f"--duration={seconds}",
                f"--pid={pid}",
                f"--output={output}",
            ],
            capture_output=True,
            text=True,
            errors="replace",
        )
        if result.returncode != 0:
            typer.echo(result.stderr, err=True)
            raise typer.Exit(1)
        # A command line or a file name in a stack can hold any bytes.
        return count_gil_samples(json.loads(output.read_text(encoding="utf-8", errors="replace")))


def _measure_gil(py_spy: str, pid: int, seconds: int) -> dict[int, tuple[float, float]]:
    window = min(_CHUNK_SECONDS, seconds)
    ends = [*range(window, seconds, window), seconds]
    # Split the penultimate chunk where the trailing full window begins. This lets
    # the last two windows overlap without recording any part of the run twice.
    boundaries = sorted(set(ends) | {end - window for end in ends})
    totals: dict[int, Counter[int]] = {0: Counter()}
    for start, end in pairwise(boundaries):
        totals[end] = totals[start] + _record_gil(py_spy, pid, end - start)
    return {
        worker: (
            count / (seconds * _SAMPLE_RATE),
            max(totals[end][worker] - totals[end - window][worker] for end in ends)
            / (window * _SAMPLE_RATE),
        )
        for worker, count in totals[seconds].items()
    }


def profile(
    seconds: int = typer.Option(60, min=1, help="How long to measure."),
    skip: float = typer.Option(0.0, min=0, help="Seconds to wait first, while the stack starts."),
    pid: int | None = typer.Option(None, min=1, help="Local coordinator PID to profile."),
    scale: float = typer.Option(
        JETSON_SLOWDOWN,
        help="How much slower the slowest supported machine is than this one. 1 on a Jetson.",
    ),
    json_path: Path | None = typer.Option(None, "--json", help="Also write the report here."),
    compare: Path | None = typer.Option(
        None,
        "--compare",
        help="Measure nothing. Read a report written with --json and list the modules whose "
        "request in this checkout is more than 2x off the one the report suggests.",
    ),
) -> None:
    """Measure a stack started with --dtop and suggest a cpu_request for each module."""
    if compare is not None:
        report = json.loads(compare.read_text())
        declarations = (_declared(row) for row in report["workers"])
        _print(
            [row for row in declarations if row is not None and is_off(row, report["scale"])],
            report["scale"],
        )
        return

    py_spy = find_executable("py-spy")
    if py_spy is None:
        typer.echo("py-spy is not installed. It comes with the dev dependencies.", err=True)
        raise typer.Exit(1)

    if pid is None and (run := get_most_recent()) is not None:
        pid = run.pid
    hostname = socket.gethostname()
    messages: list[dict[str, Any]] = []

    def on_stats(message: dict[str, Any]) -> None:
        if message.get("hostname", hostname) == hostname and (
            pid is None or message["coordinator"]["pid"] == pid
        ):
            messages.append(message)

    transport = make_transport(RESOURCE_STATS_TOPIC)
    try:
        transport.subscribe(on_stats)
        deadline = time.monotonic() + _STATS_TIMEOUT
        while not messages and time.monotonic() < deadline:
            time.sleep(0.1)
        if not messages:
            target = f" for coordinator {pid}" if pid is not None else ""
            typer.echo(
                f"No resource stats{target}. Start the stack with `dimos --dtop run`.", err=True
            )
            raise typer.Exit(1)
        time.sleep(skip)
        first = len(messages)
        initial = messages[first - 1]
        coordinator_pid = initial["coordinator"]["pid"]
        gil = _measure_gil(py_spy, coordinator_pid, seconds)
    finally:
        transport.stop()

    measured = [m for m in messages[first:] if m["coordinator"]["pid"] == coordinator_pid]
    if not measured:
        typer.echo(
            f"No resource stats from coordinator {coordinator_pid} during the recording.", err=True
        )
        raise typer.Exit(1)
    rows = summarize(initial, measured, gil)
    peak_pss = max(sum(w["pss"] for w in m["workers"] if w["alive"]) for m in measured) / 1048576
    _print(rows, scale)
    shared = [row for row in rows if not row["dedicated"]]
    typer.echo(
        f"{len(rows)} workers ({len(rows) - len(shared)} dedicated), "
        f"{peak_pss:.0f} MB peak total worker PSS. "
        f"Highest among shared workers: "
        f"GIL peak {max((row['gil_peak'] for row in shared), default=0.0):.3f}, "
        f"wake-up p99 {max((row['wakeup_p99_ms'] for row in shared), default=0.0):.1f} ms."
    )
    if json_path is not None:
        json_path.write_text(
            json.dumps({"seconds": seconds, "scale": scale, "workers": rows}, indent=2) + "\n"
        )
