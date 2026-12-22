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

"""Unit tests for pose filling and dataset validation (no LFS data).

The end-to-end `dimos map pose-fill` path against a real recording lives in
`test_cli.py` (self-hosted).
"""

from __future__ import annotations

import math
from pathlib import Path
import shlex
from unittest.mock import patch

import pytest
from typer.testing import CliRunner

from dimos.cli.dimos import main as cli_app
from dimos.mapping.cli.pose_fill import pose_fill, pose_fill_db
from dimos.mapping.cli.recording_copy import copy_recorded_stream
from dimos.memory.blobstore.file import FileBlobStore
from dimos.memory.codecs.pickle import PickleCodec
from dimos.memory.store.memory import MemoryStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3


def test_pose_fill_attaches_nearest_pose() -> None:
    """Each target obs gets the nearest pose-source pose; payload is preserved."""
    with MemoryStore() as store:
        target = store.stream("image", str)
        poses = store.stream("odom", Transform)
        target.append("img0", ts=0.0)
        poses.append(Transform(translation=Vector3(1.0, 0.0, 0.0)), ts=0.001)

        out = pose_fill(target, poses, tolerance=0.05).to_list()

    assert len(out) == 1
    assert out[0].data == "img0"
    assert out[0].pose_tuple is not None
    assert out[0].pose_tuple[:3] == (1.0, 0.0, 0.0)


def test_pose_fill_mount_composes_static_child_transform() -> None:
    """`mount` composes ``world_base + mount`` onto each attached pose."""
    with MemoryStore() as store:
        target = store.stream("image", str)
        poses = store.stream("odom", Transform)
        target.append("img0", ts=0.0)
        # Base pose 1m forward in x; mount offsets 1m in y (identity rotations).
        poses.append(Transform(translation=Vector3(1.0, 0.0, 0.0)), ts=0.001)
        mount = Transform(translation=Vector3(0.0, 1.0, 0.0), rotation=Quaternion())

        out = pose_fill(target, poses, tolerance=0.05, mount=mount).to_list()

    assert len(out) == 1
    assert out[0].pose_tuple is not None
    # Identity rotations → composed translation is the component-wise sum.
    assert out[0].pose_tuple[:3] == (1.0, 1.0, 0.0)


@pytest.fixture
def pose_fill_source(tmp_path: Path) -> Path:
    src = tmp_path / "memory.db"
    with SqliteStore(path=str(src)) as store:
        store.stream("lidar", str).append("matched", ts=1.0)
        store.stream("lidar").append("unmatched", ts=2.0)
        store.stream("odom", Transform).append(
            Transform(translation=Vector3(1.0, 2.0, 3.0)), ts=1.01
        )
        store.stream("other", str).append("preserved", ts=1.0, pose=(4, 5, 6))
    return src


@pytest.mark.parametrize("out", [[], ["--out", "camera #1's copy.db"]], ids=["default", "explicit"])
def test_printed_command_inspects_the_copy(pose_fill_source, tmp_path, monkeypatch, out):
    monkeypatch.chdir(tmp_path)
    runner = CliRunner()
    args = ["map", "pose-fill", str(pose_fill_source), "--target", "other", "--streams", "other"]
    written = runner.invoke(cli_app, [*args, *out])
    assert written.exit_code == 0, written.output
    command = shlex.split(written.output.split("now run: ")[1].strip())
    assert command[:3] == ["dimos", "mem", "summary"]

    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)
    summary = runner.invoke(cli_app, command[1:])
    assert summary.exit_code == 0, summary.output
    assert "other" in summary.output and "Poses" in summary.output
    assert "odom" not in summary.output


@pytest.mark.parametrize(
    ("target", "pose_source", "streams", "match"),
    [
        pytest.param("missing", "odom", None, "target stream 'missing'", id="missing-target"),
        pytest.param("lidar", "odom", ["odom"], "target stream 'lidar'", id="excluded-target"),
        pytest.param(
            "lidar", "missing", None, "pose_source stream 'missing'", id="missing-pose-source"
        ),
        pytest.param(
            "missing",
            "odom",
            ["missing"],
            "streams not found.*missing",
            id="selected-missing-target",
        ),
        pytest.param(
            "lidar",
            "odom",
            ["lidar", "missing"],
            "streams not found.*missing",
            id="missing-other-stream",
        ),
    ],
)
def test_pose_fill_db_rejected_run_leaves_no_destination(
    pose_fill_source, tmp_path, target, pose_source, streams, match
):
    dest = tmp_path / "memory_posed.db"

    with pytest.raises(ValueError, match=match):
        pose_fill_db(
            pose_fill_source, dest, target=target, pose_source=pose_source, streams=streams
        )

    assert not dest.exists()


def test_pose_fill_db_failed_copy_leaves_no_destination(tmp_path):
    src, dest = tmp_path / "memory.db", tmp_path / "memory_posed.db"
    with SqliteStore(path=str(src)) as store:
        blobs = FileBlobStore(root=str(tmp_path / "blobs"))
        notes = store.stream("notes", str, blob_store=blobs)
        notes.append("copied", ts=1.0)
        blobs.delete("notes", notes.append("lost", ts=2.0).id)
        store.stream("odom", Transform).append(Transform(), ts=1.0)

    with pytest.raises(KeyError, match="No blob"):
        pose_fill_db(src, dest, target="odom", pose_source="odom")

    assert list(tmp_path.glob("memory_posed.db*")) == []


def test_pose_fill_db_copies_selected_streams(pose_fill_source, tmp_path):
    dest = tmp_path / "memory_posed.db"

    written = pose_fill_db(pose_fill_source, dest, streams=["lidar", "other"])

    assert written == {"lidar": 1, "other": 1}
    with SqliteStore(path=str(dest), must_exist=True) as store:
        assert store.list_streams() == ["lidar", "other"]
        assert [(obs.data, obs.pose_tuple) for obs in store.stream("lidar")] == [
            ("matched", (1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0))
        ]
        assert [(obs.data, obs.pose_tuple) for obs in store.stream("other")] == [
            ("preserved", (4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 1.0))
        ]


@pytest.mark.parametrize("streams", [None, ["lidar", "aux"]])
def test_pose_fill_db_shares_window_across_offset_streams(
    tmp_path: Path, streams: list[str] | None
) -> None:
    source = tmp_path / "source.db"
    destination = tmp_path / "destination.db"
    with SqliteStore(path=str(source)) as store:
        store.stream("reference", str).append("start", ts=100.0)
        for ts in (100.25, 101.0, 101.25, 101.5, 102.0):
            store.stream("lidar", str).append(f"scan-{ts}", ts=ts)
        for ts in (100.5, 101.0, 101.25, 101.5, 102.0):
            store.stream("odom", Transform).append(Transform(), ts=ts)
        for ts in (100.75, 101.0, 101.25, 101.5, 102.0):
            store.stream("aux", str).append(f"aux-{ts}", ts=ts)

    written = pose_fill_db(source, destination, streams=streams, seek=1.0, duration=0.5)

    expected = {"lidar": 2, "aux": 2}
    if streams is None:
        expected.update(reference=0, odom=2)
    assert written == expected
    with SqliteStore(path=str(destination), must_exist=True) as store:
        assert [obs.ts for obs in store.stream("lidar").order_by("ts")] == [101.0, 101.25]
        assert [obs.ts for obs in store.stream("aux").order_by("ts")] == [101.0, 101.25]


def test_pose_fill_db_preserves_inline_value(tmp_path):
    source = tmp_path / "source.db"
    destination = tmp_path / "posed.db"
    with SqliteStore(path=source) as store:
        store.stream("reading", float).append(3.75, ts=1.0)
        store.stream("odom", Transform).append(Transform(translation=Vector3(1, 2, 3)), ts=1.0)

    pose_fill_db(source, destination, target="reading")

    with SqliteStore(path=destination, must_exist=True) as store:
        row = store.stream("reading").first()
        assert (row.data, row.pose_tuple) == (3.75, (1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0))


def test_pose_fill_preserves_mixed_payloads_at_new_ids(tmp_path: Path) -> None:
    source, destination = tmp_path / "source.db", tmp_path / "posed.db"
    with SqliteStore(path=source) as store:
        stream = store.stream("mixed", object)
        odom = store.stream("odom", Transform)
        for ts, value in enumerate(["skipped", 0, "copied"]):
            stream.append(value, ts=float(ts))
            odom.append(Transform(), ts=float(ts))

    pose_fill_db(source, destination, target="mixed", streams=["mixed"], seek=1.0)

    with SqliteStore(path=destination, must_exist=True) as store:
        assert [(row.id, row.data) for row in store.stream("mixed").order_by("ts")] == [
            (1, 0),
            (2, "copied"),
        ]


def test_copy_eager_mixed_nan_at_new_id(tmp_path: Path) -> None:
    destination = tmp_path / "copy.db"
    codec = PickleCodec()
    payloads = {codec.encode(value): value for value in (math.nan, b"frame")}
    with (
        patch.object(PickleCodec, "decode", side_effect=payloads.__getitem__),
        SqliteStore(path=tmp_path / "source.db") as source,
        SqliteStore(path=destination) as output,
    ):
        mixed = source.stream("mixed", object, eager_blobs=True, codec=codec)
        for index, value in enumerate((1.5, 0, math.nan, b"frame")):
            mixed.append(value, ts=float(index))
        rows = mixed.order_by("ts").offset(1)
        assert copy_recorded_stream(source, "mixed", output, "copied", rows, verify=True) == 3

        with SqliteStore(path=destination, read_only=True) as reader:
            zero, missing, frame = reader.stream("copied", object).order_by("ts")
            assert (zero.data, missing.id, frame.data) == (0, 2, b"frame")
            assert isinstance(missing.data, float) and math.isnan(missing.data)
