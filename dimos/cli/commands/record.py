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

"""`dimos record` commands: record a run that is already going, and stop recording it."""

from __future__ import annotations

from pathlib import Path
import time
from typing import TYPE_CHECKING

import typer

from dimos.constants import RECORDINGS_DIR
from dimos.core.run_registry import list_runs

if TYPE_CHECKING:
    from dimos.core.run_registry import RecorderEntry, RunEntry

record_app = typer.Typer(help="Record a running DimOS instance")

_RUN_OPTION = typer.Option(
    "", "--run", "-r", help="Run ID. Default: the most recently started running instance"
)


def report_stopped(recorder: RecorderEntry, finished: bool) -> None:
    if finished:
        typer.echo(f"  Recording finished: {recorder.path}")
    else:
        typer.echo(f"  Recording was not finished, see {recorder.log}: {recorder.path}", err=True)


def _running(run_id: str) -> RunEntry:
    runs = list_runs(alive_only=True)
    if run_id:
        runs = [run for run in runs if run.run_id == run_id]
    if not runs:
        typer.echo(f"No running DimOS instance{f' {run_id}' if run_id else ''}", err=True)
        raise typer.Exit(1)
    return runs[-1]


@record_app.command()
def start(
    run_id: str = _RUN_OPTION,
    topics: str = typer.Option(
        "*", "--topics", help="Comma-separated globs on stream names to record"
    ),
) -> None:
    """Start recording a running instance to a new MCAP file."""
    from dimos.experimental.memory.rust_cli_recorder import RecorderStartError, start_recorder

    entry = _running(run_id)
    if entry.zenoh_session is None:
        typer.echo(f"Error: {entry.run_id} is not on zenoh, which the recorder needs", err=True)
        raise typer.Exit(1)
    # Named by its start time, so each start in a run writes its own file.
    path = RECORDINGS_DIR / entry.run_id / f"memory-{time.strftime('%H%M%S')}.mcap"
    try:
        recorder = start_recorder(
            path=path,
            log_dir=Path(entry.log_dir),
            run_pid=entry.pid,
            key_prefix=entry.key_prefix,
            session=entry.zenoh_session,
            topics=topics,
        )
    except (RecorderStartError, OSError) as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(1) from error
    entry.recorders.append(recorder)
    entry.save()
    typer.echo(f"Recording {entry.run_id} to {recorder.path}")
    typer.echo("  Stop:      dimos record stop")


@record_app.command()
def stop(run_id: str = _RUN_OPTION) -> None:
    """Finish the recordings of a running instance. The instance keeps running."""
    from dimos.experimental.memory.rust_cli_recorder import recorder_state, stop_recorder

    entry = _running(run_id)
    recording = [recorder for recorder in entry.recorders if recorder_state(recorder) != "dead"]
    if not recording:
        typer.echo(f"No recorder is running for {entry.run_id}", err=True)
        raise typer.Exit(1)
    for recorder in recording:
        typer.echo(f"Finishing {recorder.path}...")
        report_stopped(recorder, stop_recorder(recorder))
    entry.recorders = []
    entry.save()
