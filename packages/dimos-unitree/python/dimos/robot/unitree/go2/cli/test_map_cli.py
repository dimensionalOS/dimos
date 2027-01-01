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

"""End-to-end tests for the `dimos map` verbs of unitree, run in-process.

Each test invokes the real CLI against the `go2_short` recording (60s) and asserts on
the .rrd it writes. A short `--duration` snippet keeps every invocation to a few seconds,
and `--no-gui` stops the verbs from spawning a rerun viewer.
"""

from __future__ import annotations

from pathlib import Path
import traceback

import pytest
from typer.testing import CliRunner

pytest.importorskip("dimos.registry.visualization", reason="dimos-visualization is not installed")

from rerun.experimental import RrdReader

from dimos.cli.dimos import main
from dimos.utils.data import get_data

# These drive the real CLI against a downloaded recording (CPU voxel accumulation,
# multi-second runs), so self-hosted runner only.
pytestmark = pytest.mark.self_hosted

# A few seconds in, then a couple of seconds long. Small enough to stay fast,
# long enough that the robot moves (so dedup/PGO/markers have something to do).
SEEK = 4.0
DURATION = 3.0


def _run(*args: str) -> None:
    """Invoke `dimos map <args>` and fail with its output and traceback when it does."""
    result = CliRunner().invoke(main, ["map", *args])
    output = result.output
    if result.exception is not None and not isinstance(result.exception, SystemExit):
        output += "\n" + "".join(traceback.format_exception(result.exception))
    assert result.exit_code == 0, output


def _entity_paths(rrd: Path) -> set[str]:
    """Entities of a finished .rrd. Raises while the recording is still open."""
    reader = RrdReader(rrd)
    reader.store()  # reads the footer, which is written when the recording is closed
    return set(reader.stream().collect().schema().entity_paths())


@pytest.fixture(scope="module")
def dataset() -> str:
    """Download the go2_short recording; return its reference without the suffix."""
    get_data("8a19846a0adf5755815fd039492c0255/go2_short.db")
    return "8a19846a0adf5755815fd039492c0255/go2_short"


def test_replay_snippet(dataset: str, tmp_path: Path) -> None:
    out = tmp_path / "replay.rrd"
    _run("replay", dataset, "--out", str(out), "--no-gui", "--duration", str(DURATION))
    # Flushed and closed by the time the viewer would open it.
    assert "/world/camera/image" in _entity_paths(out)


def test_replay_marker_snippet(dataset: str, tmp_path: Path) -> None:
    out = tmp_path / "markers.rrd"
    _run("replay-marker", dataset, "--out", str(out), "--no-gui", "--duration", str(DURATION))
    assert "/world/camera/image" in _entity_paths(out)


def test_replay_map_final_snippet(dataset: str, tmp_path: Path) -> None:
    out = tmp_path / "replay_map.rrd"
    # CPU device keeps the voxel accumulation runnable without a GPU.
    _run(
        "replay",
        dataset,
        "--out",
        str(out),
        "--no-gui",
        "--duration",
        str(DURATION),
        "--map-final",
        "--map-carve-columns",
        "--map-device",
        "CPU:0",
    )
    assert out.exists() and out.stat().st_size > 0


def test_global_snippet(dataset: str, tmp_path: Path) -> None:
    out = tmp_path / "global.rrd"
    # CPU device + small block budget keeps this runnable without a GPU.
    # --seek exercises the snippet offset alongside --duration.
    _run(
        "global",
        dataset,
        "--out",
        str(out),
        "--no-gui",
        "--seek",
        str(SEEK),
        "--duration",
        str(DURATION),
        "--device",
        "CPU:0",
        "--block-count",
        "100000",
    )
    # The path is a few hundred bytes, so it sits in the SDK batcher until a flush.
    assert "/world/raw_map/path" in _entity_paths(out)
