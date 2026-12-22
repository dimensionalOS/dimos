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

"""HDF5 round trips and publication of standalone files and DataPrep builds."""

from __future__ import annotations

from collections.abc import Generator, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, nullcontext
import json
from pathlib import Path
from typing import Any
from unittest.mock import patch

import h5py
from h5py._objects import phil
import numpy as np
import pytest

from dimos.imitation.dataprep import build
from dimos.imitation.dataprep.build import inspect_dataset, run_dataprep
from dimos.imitation.dataprep.formats.hdf5.reader import inspect
from dimos.imitation.dataprep.formats.hdf5.writer import write
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    EpisodeExtractor,
    FeatureSpec,
    OutputConfig,
    RecordingSchema,
    Sample,
    SyncConfig,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState


def _samples(n_episodes: int = 2, n_frames: int = 3) -> Iterator[Sample]:
    """obs `state` (4-vec) + `action` (2-vec), `n_frames` per episode."""
    for ep in range(n_episodes):
        for i in range(n_frames):
            yield Sample(
                ts=float(i),
                episode_id=f"ep_{ep:06d}",
                observation={"state": (np.arange(4, dtype=np.float32) + i)},
                action={"action": np.full(2, float(i), dtype=np.float32)},
                task_label=f"task {ep}",
                complementary_info={"is_filled": np.asarray([i == 1], dtype=np.bool_)},
            )


def test_hdf5_roundtrip_counts_and_shapes(tmp_path: Path) -> None:
    out = OutputConfig(
        format="hdf5",
        path=tmp_path / "session",
        metadata={"fps": 20.0, "robot": "xarm7"},
    )
    path = write(_samples(), out)
    assert path.suffix == ".hdf5"
    assert path.exists()

    info = inspect(path)
    assert info["format"] == "hdf5"
    assert info["episodes"] == 2
    assert info["frames"] == 6
    assert info["fps"] == 20.0
    assert info["robot"] == "xarm7"
    assert info["observation"]["state"]["shape"] == [4]
    assert info["action"]["action"]["shape"] == [2]
    assert info["shapes_uniform"] is True
    assert info["has_stats"] is True
    assert info["episode_lengths"] == {"min": 3, "max": 3, "mean": 3.0, "uniform": True}
    with h5py.File(path, "r") as dataset:
        np.testing.assert_array_equal(
            dataset["episodes/episode_000000/complementary_info/is_filled"][:],
            [[False], [True], [False]],
        )


def test_hdf5_extension_appended_when_missing(tmp_path: Path) -> None:
    # path with no suffix → writer appends .hdf5
    out = OutputConfig(format="hdf5", path=tmp_path / "noext")
    path = write(_samples(n_episodes=1, n_frames=2), out)
    assert path.name == "noext.hdf5"


@pytest.fixture
def build_config(tmp_path: Path) -> DataPrepConfig:
    source = tmp_path / "recording.db"
    with SqliteStore(path=str(source)) as store:
        stream = store.stream("joints", JointState, codec="lcm")
        for ts in (1, 2, 3):
            stream.append(JointState(ts=ts, name=["elbow"], position=[ts]), ts=ts)
    state = FeatureSpec(
        stream="joints", field="position", dtype="float32", shape=(1,), names=["elbow"]
    )
    return DataPrepConfig(
        source=str(source),
        recording_schema=RecordingSchema(
            episodes=EpisodeExtractor(extractor="ranges", ranges=[(1, 2)]),
            observation={"state": state},
            sync=SyncConfig(anchor="state", rate_hz=1, tolerance_ms=0),
        ),
        output=OutputConfig(format="hdf5", path=tmp_path / "out" / "pick"),
    )


def test_standalone_interrupted_stream(tmp_path: Path) -> None:
    output = OutputConfig(format="hdf5", path=tmp_path / "session.h5")

    def broken() -> Iterator[Sample]:
        yield from _samples(1, 1)
        raise OSError("missing frame")

    with pytest.raises(OSError, match="missing frame"):
        write(broken(), output)
    assert not list(tmp_path.iterdir())

    data = write(_samples(), output)
    before = data.read_bytes()
    with pytest.raises(OSError, match="missing frame"):
        write(broken(), output)
    with pytest.raises(ValueError, match="empty"):
        write(iter(()), output)
    assert data.read_bytes() == before
    assert inspect(data)["frames"] == 6
    assert list(tmp_path.iterdir()) == [data]


def test_open_input_preserves_unread_samples(tmp_path: Path) -> None:
    output = OutputConfig(format="hdf5", path=tmp_path / "input.h5")
    path = write(_samples(), output)
    before = path.read_bytes()
    stream = _samples(1, 2)
    with (
        h5py.File(path, "r", driver="stdio", locking=False),
        pytest.raises(OSError, match="already open"),
    ):
        write(stream, output)
    assert len(list(stream)) == 2

    def subset(fileobj: bool) -> Generator[Sample, None, None]:
        yield from _samples(1, 1)  # The source can open after the first frame.
        with (
            path.open("rb") if fileobj else nullcontext(path) as handle,
            h5py.File(handle, "r", locking=False) as source,
        ):
            state = source["episodes/episode_000000/observation/state"][0]
            yield Sample(ts=0, episode_id="first", observation={"state": state}, action={})

    for fileobj, reason in ((False, "already open"), (True, "file object")):
        with closing(subset(fileobj)) as lazy, pytest.raises(OSError, match=reason):
            write(lazy, output)
    assert path.read_bytes() == before
    assert inspect(path)["frames"] == 6
    assert list(tmp_path.iterdir()) == [path]
    other = OutputConfig(format="hdf5", path=tmp_path / "other.h5")
    assert inspect(write(subset(True), other))["frames"] == 2
    assert inspect(write(subset(False), other))["frames"] == 2


def test_rebuild_during_unrelated_close(tmp_path: Path) -> None:
    output = OutputConfig(format="hdf5", path=tmp_path / "out.h5")
    path = write(_samples(), output)
    other = write(_samples(), OutputConfig(format="hdf5", path=tmp_path / "other.h5"))
    get_ids = h5py.h5f.get_obj_ids

    with h5py.File(other, "r") as reader, ThreadPoolExecutor(1) as pool:
        # Try to close between enumeration and lookup without blocking on the scan.
        def try_close() -> None:
            if phil.acquire(False):
                try:
                    reader.close()
                finally:
                    phil.release()

        def list_then_close(*args: Any, **kwargs: Any) -> list[Any]:
            ids: list[Any] = get_ids(*args, **kwargs)
            if reader:
                pool.submit(try_close).result(timeout=5)
            return ids

        with patch.object(h5py.h5f, "get_obj_ids", list_then_close):
            write(_samples(1, 2), output)
    assert inspect(path)["frames"] == 2


def test_rebuild_commits_only_complete_pair(build_config: DataPrepConfig) -> None:
    data = run_dataprep(build_config)
    meta = data.with_suffix(".dimos_meta.json")
    data.chmod(0o640)
    meta.chmod(0o600)
    before = data.read_bytes(), meta.read_bytes()
    build_config.recording_schema.episodes.ranges = [(1, 3)]

    # Fail in HDF5 finalization, then in JSON after HDF5 closed.
    for metadata, error in (({"robot": "arm\x00"}, ValueError), ({"x": {(1,): 0}}, TypeError)):
        build_config.output.metadata = metadata
        with pytest.raises(error):
            run_dataprep(build_config)
        assert (data.read_bytes(), meta.read_bytes()) == before

    build_config.output.metadata = {"robot": "arm"}
    with patch.object(build, "iter_episode_samples", return_value=_samples(1, 1)):
        with pytest.raises(RuntimeError, match="frame"):
            run_dataprep(build_config)
    assert (data.read_bytes(), meta.read_bytes()) == before
    assert inspect_dataset(data)["frames"] == 2

    assert run_dataprep(build_config) == data
    assert inspect_dataset(data)["frames"] == 3
    assert json.loads(meta.read_text())["quality_reports"][0]["emitted_frames"] == 3
    assert data.stat().st_mode & 0o777 == 0o640
    assert meta.stat().st_mode & 0o777 == 0o600
    assert set(data.parent.iterdir()) == {data, meta}


@pytest.mark.parametrize("name", ["pick.hdf5", "pick.dimos_meta.json"])
@pytest.mark.parametrize("kind", ["source", "symlink", "hardlink", "read-only"])
def test_unsafe_output_rejected_before_streaming(
    build_config: DataPrepConfig, kind: str, name: str
) -> None:
    target = build_config.output.path.parent / name
    target.parent.mkdir()
    source = Path(build_config.source)
    before = source.read_bytes()
    if kind == "source":
        # The .db name itself can be a link to the proposed output.
        source.rename(target)
        source.symlink_to(target)
    elif kind == "symlink":
        target.symlink_to(source)
    elif kind == "hardlink":
        # A second name need not be the configured recording.
        other = source.with_name("other")
        other.write_bytes(before)
        target.hardlink_to(other)
    else:
        target.write_bytes(before)
        target.chmod(0o444)

    with (
        patch.object(build, "iter_episode_samples", return_value=_samples(1, 2)) as stream,
        pytest.raises(OSError),
    ):
        run_dataprep(build_config)
    stream.assert_not_called()
    assert source.read_bytes() == target.read_bytes() == before
    assert not list(target.parent.glob(".hdf5-*"))


@pytest.mark.parametrize("change", ["alias", "truncated", "shared"])
def test_unusable_staging_preserves_sources_and_outputs(
    build_config: DataPrepConfig, change: str
) -> None:
    data = run_dataprep(build_config)
    meta = data.with_suffix(".dimos_meta.json")
    original = {p: p.read_bytes() for p in (data, meta, Path(build_config.source))}

    def frames() -> Iterator[Sample]:
        yield from _samples(1, 2)
        (directory,) = data.parent.glob(".hdf5-*")
        if change == "alias":
            (directory / meta.name).symlink_to(data)
        elif change == "shared":
            directory.chmod(0o755)
        else:
            staged = directory / data.name
            staged.unlink()
            staged.write_bytes(b"partial")

    with patch.object(build, "iter_episode_samples", return_value=frames()), pytest.raises(OSError):
        run_dataprep(build_config)
    assert {p: p.read_bytes() for p in original} == original
    assert set(data.parent.iterdir()) == {data, meta}


@pytest.mark.parametrize("existing", [False, True])
def test_does_not_replace_a_different_export(tmp_path: Path, existing: bool) -> None:
    output = OutputConfig(format="hdf5", path=tmp_path / "pick.h5")
    if existing:
        write(_samples(), output)

    def frames() -> Iterator[Sample]:
        yield from _samples(1, 1)
        other = tmp_path / "other"
        other.write_bytes(b"another export")
        other.replace(output.path)

    with pytest.raises(FileExistsError):
        write(frames(), output)
    assert output.path.read_bytes() == b"another export"
    assert list(tmp_path.iterdir()) == [output.path]


@pytest.mark.parametrize(
    ("failure", "existing"),
    [
        ("after_meta", True),
        ("before_data", False),
        ("before_data", True),
        ("after_data", True),
        ("lost_stage", True),
        ("rollback", True),
    ],
)
def test_interrupted_pair(
    build_config: DataPrepConfig, monkeypatch: pytest.MonkeyPatch, existing: bool, failure: str
) -> None:
    data = build_config.output.path.with_suffix(".hdf5")
    meta = data.with_suffix(".dimos_meta.json")
    if existing:
        run_dataprep(build_config)
        meta.chmod(0o640)
    before = {p: p.read_bytes() for p in data.parent.glob("*")}
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    replace = Path.replace

    def interrupt(src: Path, dst: Path) -> Path:
        if src.name != dst.name:
            if failure == "rollback":
                raise OSError("restore")
            return replace(src, dst)
        if dst == data and failure == "lost_stage":
            src.unlink()
        if dst == data and failure in ("before_data", "rollback"):
            raise OSError("commit")
        result = replace(src, dst)
        if (dst == meta and failure == "after_meta") or (dst == data and failure == "after_data"):
            raise KeyboardInterrupt
        return result

    monkeypatch.setattr(Path, "replace", interrupt)
    with pytest.raises(KeyboardInterrupt if failure.startswith("after") else OSError) as caught:
        run_dataprep(build_config)
    if failure == "after_data":
        assert inspect(data)["frames"] == 3
        assert json.loads(meta.read_text())["quality_reports"][0]["emitted_frames"] == 3
        assert set(data.parent.iterdir()) == {data, meta}
    elif failure == "rollback":
        (backup,) = data.parent.glob("*/previous.json")
        assert backup.read_bytes() == before[meta]
        assert backup.parent.stat().st_mode & 0o077 == 0
        assert str(backup) in str(caught.value)
        assert data.read_bytes() == before[data]
    else:
        assert {p: p.read_bytes() for p in data.parent.iterdir()} == before
    if existing:
        assert meta.stat().st_mode & 0o777 == 0o640


def test_hdf5_stats_values_match(tmp_path: Path) -> None:
    out = OutputConfig(format="hdf5", path=tmp_path / "s.hdf5")
    path = write(_samples(n_episodes=1, n_frames=3), out)
    with h5py.File(path, "r") as f:
        assert "observation.state" in f["stats"]
        # state = [0..3]+i for i in 0,1,2 → per-dim mean = base + mean(0,1,2)=base+1
        mean = f["stats"]["observation.state"]["mean"][:]
        np.testing.assert_allclose(mean, np.arange(4) + 1.0)


def test_unlabeled_range_samples_use_configured_default_task(tmp_path: Path) -> None:
    config = OutputConfig(
        format="hdf5",
        path=tmp_path / "ranges.hdf5",
        metadata={"default_task_label": "manual range"},
    )
    samples = (sample.model_copy(update={"task_label": None}) for sample in _samples())

    root = write(samples, config)

    with h5py.File(root) as dataset:
        assert dataset["tasks"].attrs["task_0"] == "manual range"
        assert dataset.attrs["num_frames"] == 6
