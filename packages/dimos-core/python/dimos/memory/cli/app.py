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

"""``dimos mem`` — memory store commands."""

from __future__ import annotations

import typer

from dimos.memory.cli.summary import main as _summary_main

mem_app = typer.Typer(help="memory store commands", no_args_is_help=True)
mem_app.command("summary")(_summary_main)


@mem_app.command()
def rerun(
    path: str = typer.Argument(
        ...,
        help=(
            "Store .db/.mcap: path, data reference, cwd/data name, recording folder, or downloaded name. "
            "Upload ID prefixes match only the first 8 characters stored in download filenames."
        ),
    ),
    out: str = typer.Option(None, "--out", help="Output .rrd (default: alongside the source)"),
    seek: float | None = typer.Option(
        None, "--seek", help="Start N seconds after the recording's earliest observation"
    ),
    seconds: float | None = typer.Option(
        None, "--seconds", help="Duration in seconds (end excluded with --seek, included otherwise)"
    ),
    no_gui: bool = typer.Option(False, "--no-gui", help="Write the .rrd but don't open the viewer"),
    root: str = typer.Option(
        None, "--root", help="Nest every stream under this entity path (<root>/<name>)"
    ),
) -> None:
    """Render a memory store into rerun (writes a .rrd, then opens the viewer).

    The detached viewer stays open after this command exits.
    Close the viewer window separately; Ctrl+C and dimos stop will not close it.
    """
    # Load memory dependencies only when running the command.
    from dimos.memory.cli.dataset import AmbiguousDatasetError, open_store, resolve_dataset
    from dimos.memory.cli.render import RenderError, render_store, validate_render_times
    from dimos.memory.errors import InvalidDatasetError

    try:
        validate_render_times(seek, seconds)
        store = open_store(resolve_dataset(path), read_only=True)
    except RenderError as exc:
        raise typer.BadParameter(str(exc)) from exc
    except (FileNotFoundError, AmbiguousDatasetError, InvalidDatasetError) as exc:
        raise typer.BadParameter(str(exc), param_hint="PATH") from exc

    try:
        with store:
            render_store(store, out=out, seek=seek, seconds=seconds, no_gui=no_gui, root=root)
    except RenderError as exc:
        raise typer.BadParameter(str(exc)) from exc
    except InvalidDatasetError as exc:
        raise typer.BadParameter(str(exc), param_hint="PATH") from exc
