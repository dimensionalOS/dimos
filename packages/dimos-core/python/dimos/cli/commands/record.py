# Copyright 2026-2027 Dimensional Inc.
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

from itertools import chain, count
import time
from typing import TYPE_CHECKING

import typer

from dimos.core.global_config import global_config
from dimos.core.run_registry import RunEntry, get_most_recent, list_runs

if TYPE_CHECKING:
    from collections.abc import Iterator

    from dimos.experimental.memory.rust_cli_recorder import RecorderEntry

record_app = typer.Typer(help="Record a running DimOS instance")

_RUN_OPTION = typer.Option(
    "", "--run", "-r", help="Run ID. Default: the running instance of the active domain"
)


def recording(entry: RunEntry) -> list[RecorderEntry]:
    """The recorders of the run that have not exited."""
    from dimos.experimental.memory.rust_cli_recorder import recorder_state, run_recorders

    return [
        recorder
        for recorder in run_recorders(entry)
        if recorder_state(recorder) in ("recording", "finishing")
    ]


def stop_recorders(entry: RunEntry, *, force: bool = False) -> list[RecorderEntry]:
    """Finish the files of the run's recorders and say how it went. ``force`` kills them instead."""
    from dimos.experimental.memory.rust_cli_recorder import stop_recorder

    recorders = recording(entry)
    for recorder in recorders:
        # A long recording takes a while to index, and only force cuts that short.
        typer.echo(f"Finishing {recorder.path}...")
        if stop_recorder(recorder, force=force):
            typer.echo(f"  Recording finished: {recorder.path}")
        else:
            typer.echo(
                f"  Recording was not finished, see {recorder.log}: {recorder.path}", err=True
            )
    return recorders


def _running(run_id: str) -> RunEntry:
    if run_id:
        entry = next((run for run in list_runs(alive_only=True) if run.run_id == run_id), None)
    else:
        entry = get_most_recent(
            alive_only=True,
            domain_id=global_config.domain_id,
            include_legacy="domain_id" not in global_config.model_fields_set,
        )
    if entry is None:
        typer.echo(f"No running DimOS instance{f' {run_id}' if run_id else ''}", err=True)
        raise typer.Exit(1)
    return entry


def _file_names() -> Iterator[str]:
    """The names a new recording tries in turn: the start time, then numbered after it."""
    stamp = time.strftime("%H%M%S")
    numbered = (f"memory-{stamp}-{number}.mcap" for number in count(2))
    return chain([f"memory-{stamp}.mcap"], numbered)


@record_app.command()
def start(
    run_id: str = _RUN_OPTION,
    topics: str = typer.Option(
        "*", "--topics", help="Comma-separated globs on stream names to record"
    ),
) -> None:
    """Start recording a running instance to a new MCAP file."""
    from dimos.experimental.memory.rust_cli_recorder import (
        RecorderStartError,
        RecordingNameTakenError,
        start_recorder,
    )

    entry = _running(run_id)
    # start_recorder claims a name atomically, so a start racing this one makes it try the next.
    for file_name in _file_names():
        try:
            recorder = start_recorder(entry, file_name=file_name, topics=topics)
            break
        except RecordingNameTakenError:
            continue
        except (RecorderStartError, OSError) as error:
            typer.echo(f"Error: {error}", err=True)
            raise typer.Exit(1) from error
    typer.echo(f"Recording {entry.run_id} to {recorder.path}")
    typer.echo("  Stop:      dimos record stop")


@record_app.command()
def stop(run_id: str = _RUN_OPTION) -> None:
    """Finish the recordings of a running instance. The instance keeps running."""
    entry = _running(run_id)
    if not stop_recorders(entry):
        typer.echo(f"No recorder is running for {entry.run_id}", err=True)
        raise typer.Exit(1)
