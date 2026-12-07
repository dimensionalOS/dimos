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
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
from typing import Any

import typer

from dimos.core.resource_monitor.logger import RESOURCE_STATS_TOPIC
from dimos.core.transport_factory import make_transport
from dimos.robot.all_blueprints import all_modules

# A declared cpu_request is for the slowest supported machine, a Jetson. A share measured
# on a dev desktop is multiplied by this. Provisional: not measured on a Jetson yet.
JETSON_SLOWDOWN = 3.0

_REQUEST_STEPS = (0.05, 0.1, 0.25, 0.5)
# A module that makes a neighbor wait this long for the GIL needs a worker of its own.
_DEDICATED_WAKEUP_P99_MS = 20.0
_SAMPLE_RATE = 100
# The recording is cut into chunks of about this long, to find the busiest one.
_CHUNK_SECONDS = 10
_STATS_TIMEOUT = 5.0
# py-spy puts the process, after its ancestors, in front of every stack.
_PROCESS_FRAME = re.compile(r'(?:^|;)process (\d+):"')

Row = dict[str, Any]


def suggest_request(gil_peak: float, wakeup_p99_ms: float, scale: float) -> float | None:
    """The cpu_request for a measured module, or None when it needs a dedicated worker."""
    scaled = gil_peak * scale
    if scaled > _REQUEST_STEPS[-1] or wakeup_p99_ms > _DEDICATED_WAKEUP_P99_MS:
        return None
    return next(step for step in _REQUEST_STEPS if scaled <= step)


def count_gil_samples(raw: str) -> Counter[int]:
    """Samples per process in which one of its threads held the GIL, from `py-spy --format raw`."""
    samples: Counter[int] = Counter()
    for line in raw.splitlines():
        stack, _, count = line.rpartition(" ")
        samples[int(_PROCESS_FRAME.findall(stack)[-1])] += int(count)
    return samples


def summarize(
    messages: list[dict[str, Any]], gil_chunks: list[Counter[int]], n_samples: int
) -> list[Row]:
    """One row per worker, from the stats messages and the GIL samples of one recording.

    ``gil_chunks`` are the samples of each chunk of the recording, ``n_samples`` long.
    """
    by_pid: dict[int, list[dict[str, Any]]] = {}
    for message in messages:
        for worker in message["workers"]:
            if worker["alive"]:
                by_pid.setdefault(worker["pid"], []).append(worker)
    rows = []
    for pid, stats in by_pid.items():
        cpu = sorted(s["cpu_percent"] for s in stats)
        wakeup_p99 = sorted(s["wakeup_p99_ms"] or 0.0 for s in stats)
        gil = [chunk[pid] / n_samples for chunk in gil_chunks]
        rows.append(
            {
                "modules": stats[-1]["modules"],
                "dedicated": stats[-1]["dedicated"],
                "cpu_request": stats[-1]["cpu_requested"],
                "gil_share": sum(gil) / len(gil),
                # The busiest chunk. A request has to cover the module while it works.
                "gil_peak": max(gil),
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


def is_off(row: Row, scale: float) -> bool:
    """The module's request and what it measured differ by more than 2x."""
    if row["dedicated"] or len(row["modules"]) != 1:
        return False
    if suggest_request(row["gil_peak"], row["wakeup_p99_ms"], scale) is None:
        return True
    # A module is never asked to declare less than the smallest step.
    need = max(row["gil_peak"] * scale, _REQUEST_STEPS[0])
    return not 0.5 <= need / row["cpu_request"] <= 2


def _declared_request(module: str) -> float | None:
    """The cpu_request of a registered module class in this checkout."""
    for path in all_modules.values():
        module_path, _, name = path.rpartition(".")
        if name == module:
            request: float = getattr(importlib.import_module(module_path), name).cpu_request
            return request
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
                ", ".join(row["modules"]) + (" (dedicated)" if row["dedicated"] else ""),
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
                if len(row["modules"]) != 1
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


def _record_gil(pid: int, seconds: int) -> Counter[int]:
    """Sample the GIL of a process and its children with py-spy."""
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "gil.txt"
        result = subprocess.run(
            [
                "py-spy",
                "record",
                "--gil",
                "--subprocesses",
                # Do not pause the stack for each sample. Only the GIL holder matters here.
                "--nonblocking",
                "--format=raw",
                f"--rate={_SAMPLE_RATE}",
                f"--duration={seconds}",
                f"--pid={pid}",
                f"--output={output}",
            ],
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            typer.echo(result.stderr, err=True)
            raise typer.Exit(1)
        # A command line or a file name in a stack can hold any bytes.
        return count_gil_samples(output.read_text(errors="replace"))


def profile(
    seconds: int = typer.Option(60, help="How long to measure."),
    skip: float = typer.Option(0.0, help="Seconds to wait first, while the stack starts."),
    scale: float = typer.Option(
        JETSON_SLOWDOWN,
        help="How much slower the slowest supported machine is than this one. 1 on a Jetson.",
    ),
    json_path: Path | None = typer.Option(None, "--json", help="Also write the report here."),
    compare: Path | None = typer.Option(
        None,
        "--compare",
        help="Measure nothing. Read a report written with --json and list the modules whose "
        "request in this checkout is more than 2x off what the report measured.",
    ),
) -> None:
    """Measure a stack started with --dtop and suggest a cpu_request for each module."""
    if compare is not None:
        report = json.loads(compare.read_text())
        rows = report["workers"]
        for row in rows:
            if len(row["modules"]) == 1:
                # A module that is not registered here keeps the request it ran with.
                row["cpu_request"] = _declared_request(row["modules"][0]) or row["cpu_request"]
        _print([row for row in rows if is_off(row, report["scale"])], report["scale"])
        return

    if shutil.which("py-spy") is None:
        typer.echo("py-spy is not installed. It comes with the dev dependencies.", err=True)
        raise typer.Exit(1)

    messages: list[dict[str, Any]] = []
    transport = make_transport(RESOURCE_STATS_TOPIC)
    transport.subscribe(messages.append)
    transport.start()
    try:
        deadline = time.monotonic() + _STATS_TIMEOUT
        while not messages and time.monotonic() < deadline:
            time.sleep(0.1)
        if not messages:
            typer.echo("No resource stats. Start the stack with `dimos --dtop run`.", err=True)
            raise typer.Exit(1)
        time.sleep(skip)
        first = len(messages)
        pid = messages[-1]["coordinator"]["pid"]
        n_chunks = max(1, seconds // _CHUNK_SECONDS)
        chunk_seconds = seconds // n_chunks
        gil_chunks = [_record_gil(pid, chunk_seconds) for _ in range(n_chunks)]
        rows = summarize(messages[first:], gil_chunks, chunk_seconds * _SAMPLE_RATE)
    finally:
        transport.stop()

    _print(rows, scale)
    shared = [row for row in rows if not row["dedicated"]]
    typer.echo(
        f"{len(rows)} workers ({len(rows) - len(shared)} dedicated), "
        f"{sum(row['pss_mb'] for row in rows):.0f} MB PSS in total. "
        f"Highest among shared workers: "
        f"GIL peak {max((row['gil_peak'] for row in shared), default=0.0):.3f}, "
        f"wake-up p99 {max((row['wakeup_p99_ms'] for row in shared), default=0.0):.1f} ms."
    )
    if json_path is not None:
        json_path.write_text(
            json.dumps({"seconds": seconds, "scale": scale, "workers": rows}, indent=2) + "\n"
        )
