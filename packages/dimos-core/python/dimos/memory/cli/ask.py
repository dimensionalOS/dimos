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

"""Resumable camera recall over immutable recordings."""

from __future__ import annotations

from pathlib import Path

import typer


def main(
    index: Path = typer.Option(..., "--index", help="Separate .sqlite search database."),
    model_dir: Path | None = typer.Option(
        None,
        "--model-dir",
        envvar="DIMOS_CLIP_DIR",
        exists=True,
        file_okay=False,
        help="Local CLIP ViT-B/32 directory instead of the default model cache.",
    ),
    stdio: bool = typer.Option(False, "--stdio", help="Read JSON requests from Recordings."),
) -> None:
    """Index and search camera pictures for Recordings. Requires dimos-models."""
    if not stdio:
        raise typer.BadParameter("Use --stdio to receive frames from Recordings.")
    from dimos.core.packages import name_missing_package

    with name_missing_package("dimos mem ask"):
        from dimos.memory.camera_index import run

    run(index, model_dir)
