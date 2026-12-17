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

from collections.abc import Sequence
from itertools import chain, count
import time

import typer

from dimos.core.global_config import global_config
from dimos.core.run_registry import (
    RecorderEntry,
    RunEntry,
    get_most_recent,
    list_runs,
    registry_lock,
)

record_app = typer.Typer(help="Record a running DimOS instance")

_RUN_OPTION = typer.Option(
    "", "--run", "-r", help="Run ID. Default: the running instance of the active domain"
)


def stop_recorders(recorders: list[RecorderEntry], *, force: bool = False) -> None:
    """Finish each recorder's file and say how it went. ``force`` kills them instead."""
    if not recorders:
        return
    from dimos.experimental.memory.rust_cli_recorder import stop_recorder

    for recorder in recorders:
        # A long recording takes a while to index, and only force cuts that short.
        typer.echo(f"Finishing {recorder.path}...")
        if stop_recorder(recorder, force=force):
            typer.echo(f"  Recording finished: {recorder.path}")
        else:
            typer.echo(
                f"  Recording was not finished, see {recorder.log}: {recorder.path}", err=True
            )


def _save_recorders(
    entry: RunEntry,
    *,
    started: Sequence[RecorderEntry] = (),
    stopped: Sequence[RecorderEntry] = (),
) -> None:
    """Add and remove recorders in the saved entry of a running instance."""
    with registry_lock():
        try:
            saved = RunEntry.load(entry.registry_path)
        except FileNotFoundError:
            # The instance exited meanwhile, and took its entry with it.
            return
        saved.recorders = [r for r in saved.recorders if r not in stopped] + list(started)
        saved.save()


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


def _new_file_name(entry: RunEntry) -> str:
    """A file name the run has not used: its start time, with a number when that is taken."""
    from dimos.experimental.memory.rust_cli_recorder import recording_path

    stamp = time.strftime("%H%M%S")
    numbered = (f"memory-{stamp}-{number}.mcap" for number in count(2))
    return next(
        name
        for name in chain([f"memory-{stamp}.mcap"], numbered)
        if not recording_path(entry, name).exists()
    )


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
    try:
        recorder = start_recorder(entry, file_name=_new_file_name(entry), topics=topics)
    except (RecorderStartError, OSError) as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(1) from error
    _save_recorders(entry, started=[recorder])
    typer.echo(f"Recording {entry.run_id} to {recorder.path}")
    typer.echo("  Stop:      dimos record stop")


@record_app.command()
def stop(run_id: str = _RUN_OPTION) -> None:
    """Finish the recordings of a running instance. The instance keeps running."""
    from dimos.experimental.memory.rust_cli_recorder import recorder_state

    entry = _running(run_id)
    recording = [recorder for recorder in entry.recorders if recorder_state(recorder) != "dead"]
    if not recording:
        typer.echo(f"No recorder is running for {entry.run_id}", err=True)
        raise typer.Exit(1)
    stop_recorders(recording)
    # The dead ones go too. One that started during the wait stays.
    _save_recorders(entry, stopped=entry.recorders)
