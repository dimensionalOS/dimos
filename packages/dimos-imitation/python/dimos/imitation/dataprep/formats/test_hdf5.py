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

from collections.abc import Callable, Generator, Iterator
from contextlib import closing
import ctypes
import errno
from functools import partial
from itertools import chain, product
import json
import os
from pathlib import Path
import shutil
import stat
import struct
import subprocess
import sys
import tempfile

import h5py
import numpy as np
import pytest
import pytest_mock

from dimos.imitation.dataprep import build
from dimos.imitation.dataprep.build import inspect_dataset, run_dataprep
from dimos.imitation.dataprep.formats.hdf5 import writer as hdf5_writer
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

if sys.platform == "darwin":
    import grp
    import pwd

_DARWIN_TEST_QUALIFIERS = {
    "owner": bytes.fromhex("abcdefabcdefabcdefabcdef0000000a"),
    "group": bytes.fromhex("abcdefabcdefabcdefabcdef00000010"),
    "unknown": bytes.fromhex("11111111222233334444555555555555"),
}


def _read_darwin_xattr(path: Path, name: str) -> bytes | None:
    result = subprocess.run(["/usr/bin/xattr", "-px", name, path], capture_output=True, text=True)
    if result.returncode != 0:
        return None
    return bytes.fromhex(result.stdout)


def _set_darwin_deny_delete_child(path: Path, qualifier: bytes) -> None:
    libc = ctypes.CDLL(None, use_errno=True)
    libc.acl_init.argtypes = [ctypes.c_int]
    libc.acl_init.restype = ctypes.c_void_p
    libc.acl_create_entry.argtypes = [
        ctypes.POINTER(ctypes.c_void_p),
        ctypes.POINTER(ctypes.c_void_p),
    ]
    libc.acl_set_tag_type.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    libc.acl_set_qualifier.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
    libc.acl_get_permset.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    libc.acl_add_perm.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    libc.acl_set_fd.argtypes = [ctypes.c_int, ctypes.c_void_p]
    libc.acl_free.argtypes = [ctypes.c_void_p]
    acl = ctypes.c_void_p(libc.acl_init(1))
    assert acl
    try:
        entry = ctypes.c_void_p()
        assert libc.acl_create_entry(ctypes.byref(acl), ctypes.byref(entry)) == 0
        assert libc.acl_set_tag_type(entry, 2) == 0  # ACL_EXTENDED_DENY
        raw_qualifier = (ctypes.c_char * 16).from_buffer_copy(qualifier)
        assert libc.acl_set_qualifier(entry, raw_qualifier) == 0
        permset = ctypes.c_void_p()
        assert libc.acl_get_permset(entry, ctypes.byref(permset)) == 0
        assert libc.acl_add_perm(permset, 0x40) == 0  # ACL_DELETE_CHILD
        fd = os.open(path, os.O_RDONLY)
        try:
            assert libc.acl_set_fd(fd, acl) == 0
        finally:
            os.close(fd)
    finally:
        libc.acl_free(acl)


def _unrelated_darwin_principal(kind: str) -> str:
    if kind == "user":
        assert (pwd.getpwnam("nobody").pw_uid & 0xFFFFFFFF) not in {
            os.getuid() & 0xFFFFFFFF,
            os.geteuid() & 0xFFFFFFFF,
        }
        return "user:nobody"
    assert (grp.getgrnam("nobody").gr_gid & 0xFFFFFFFF) not in {
        gid & 0xFFFFFFFF for gid in (os.getgid(), os.getegid(), *os.getgroups())
    }
    return "group:nobody"


def _errno_stub(code: int, result: int | None = -1) -> Callable[..., int | None]:
    def stub(*_args: object) -> int | None:
        ctypes.set_errno(code)
        return result

    return stub


def _fail_replace(
    monkeypatch: pytest.MonkeyPatch,
    target_name: str,
    error: BaseException,
    *,
    after: bool = False,
) -> None:
    replace = Path.replace

    def fail(source: Path, target: Path) -> Path:
        if target.name != target_name:
            return replace(source, target)
        monkeypatch.setattr(Path, "replace", replace)  # Let rollback proceed.
        if after:
            replace(source, target)
        raise error

    monkeypatch.setattr(Path, "replace", fail)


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


def test_failed_stream_preserves_standalone_dataset(tmp_path: Path) -> None:
    output = OutputConfig(format="hdf5", path=tmp_path / "session.h5")

    def interrupted() -> Iterator[Sample]:
        yield next(_samples())
        raise OSError("missing frame")

    with pytest.raises(OSError, match="missing frame"):
        write(interrupted(), output)
    assert not list(tmp_path.iterdir())

    path = write(_samples(), output)
    assert path == output.path
    previous = path.read_bytes()
    with pytest.raises(OSError, match="missing frame"):
        write(interrupted(), output)
    assert path.read_bytes() == previous
    assert inspect_dataset(path)["frames"] == 6
    assert list(tmp_path.iterdir()) == [path]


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


@pytest.mark.parametrize("mode", ["r", "r+"])
def test_open_input_rejected_before_consuming_subset(
    build_config: DataPrepConfig, mode: str
) -> None:
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    previous = dataset.read_bytes(), sidecar.read_bytes()
    other = OutputConfig(format="hdf5", path=dataset.parent / "subset.h5")
    other.path.write_bytes(b"old output")

    def first_frame() -> Generator[Sample, None, None]:
        with h5py.File(dataset, mode) as source:
            state = source["episodes/episode_000000/observation/state"][0]
            yield Sample(ts=1, episode_id="first", observation={"state": state}, action={})

    # Exhausting the iterator closes the input, so a check at publication is too late.
    with closing(first_frame()) as source:
        samples = chain([next(source)], source)
        with pytest.raises(OSError, match="already open"):
            write(samples, build_config.output)
        subset = write(samples, other)

    assert inspect_dataset(subset)["frames"] == 1
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert inspect_dataset(dataset)["frames"] == 3
    assert set(dataset.parent.iterdir()) == {dataset, sidecar, subset}


def test_failed_rebuild_preserves_dataset_and_metadata(build_config: DataPrepConfig) -> None:
    path = run_dataprep(build_config)
    assert path == build_config.output.path.with_suffix(".hdf5")
    meta = path.parent / "pick.dimos_meta.json"
    previous = path.read_bytes(), meta.read_bytes()
    build_config.recording_schema.episodes.ranges = [(1, 3)]

    # HDF5 rejects embedded NULs when writing root attributes during finalize.
    build_config.output.metadata = {"robot": "arm\x00"}
    with pytest.raises(ValueError, match="NULL"):
        run_dataprep(build_config)
    assert (path.read_bytes(), meta.read_bytes()) == previous

    # A tuple key fails JSON encoding after the HDF5 file has been closed.
    build_config.output.metadata = {"extra": {("joint", 0): "elbow"}}
    with pytest.raises(TypeError, match="tuple"):
        run_dataprep(build_config)
    assert (path.read_bytes(), meta.read_bytes()) == previous
    assert inspect_dataset(path)["frames"] == 2

    # JSON's default=str runs after the dataset has been staged.
    class RestrictDataset:
        def __str__(self) -> str:
            path.chmod(0o440)
            return "read-only"

    build_config.output.metadata = {"access": RestrictDataset()}
    with pytest.raises(PermissionError, match="read-only"):
        run_dataprep(build_config)
    assert (path.read_bytes(), meta.read_bytes()) == previous
    assert path.stat().st_mode & 0o777 == 0o440

    path.chmod(0o600)
    build_config.output.metadata = {"robot": "arm"}
    assert run_dataprep(build_config) == path
    info = inspect_dataset(path)
    assert (info["episodes"], info["frames"], info["robot"]) == (1, 3, "arm")
    assert info["has_stats"] is True
    updated = json.loads(meta.read_text())
    assert updated["episodes"][0]["end_ts"] == 3
    assert updated["quality_reports"][0]["emitted_frames"] == 3
    assert updated["metadata"] == {"robot": "arm"}
    assert set(path.parent.iterdir()) == {path, meta}


def test_rebuild_recovers_unreadable_staging_directory(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    mocker: pytest_mock.MockerFixture,
) -> None:
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    dataset.chmod(0o640)
    sidecar.chmod(0o600)
    previous = dataset.read_bytes(), sidecar.read_bytes()
    owner_gid = dataset.stat().st_gid
    foreign_gid = owner_gid + 1000
    build_config.recording_schema.episodes.ranges = [(1, 3)]

    real_chmod = Path.chmod
    real_stat = Path.stat
    real_append = hdf5_writer._Hdf5Writer.append
    created: dict[Path, int] = {}  # Each directory keeps the group it was created with.
    setgid: dict[Path, int] = {}  # Some filesystems clear directory setgid on chmod.
    seen_modes: list[int] = []
    initial_mode = 0o300
    chmod_mode = "normal"
    # The group Linux gives new entries in the output directory and in staging, or one by name.
    gids = {"output": owner_gid, "staging": owner_gid}
    fail_write = False
    on_sample: Callable[[], None] | None = None
    late_output: Path | None = None

    def restricted_mkdtemp(*, prefix: str, dir: Path) -> str:
        if late_output is not None and seen_modes:
            # The group probe after streaming runs just before publication.
            late_output.write_bytes(b"other export")
        staging = Path(tempfile.mkdtemp(prefix=prefix, dir=dir))
        created[staging] = gids["output"]
        real_chmod(staging, initial_mode)
        setgid[staging] = initial_mode & stat.S_ISGID
        assert stat.S_IMODE(staging.lstat().st_mode) == initial_mode
        return str(staging)

    def intercept_chmod(path: Path, mode: int, *, follow_symlinks: bool = True) -> None:
        if path in created and chmod_mode != "normal":
            if chmod_mode == "raise":
                raise PermissionError(errno.EPERM, "chmod blocked")
            if chmod_mode == "noop":
                return
            mode &= ~stat.S_ISGID
        real_chmod(path, mode, follow_symlinks=follow_symlinks)
        if path in created:
            setgid[path] = mode & stat.S_ISGID

    def intercept_stat(path: Path, *, follow_symlinks: bool = True) -> os.stat_result:
        result = real_stat(path, follow_symlinks=follow_symlinks)
        if path not in created and path.parent not in created:
            if chmod_mode != "fixed" or path.parent != dataset.parent:
                return result
        fields = list(result)
        if path in created:
            fields[0] = (result.st_mode & ~stat.S_ISGID) | setgid[path]
        elif chmod_mode == "fixed" and stat.S_ISREG(result.st_mode):
            fields[0] = stat.S_IFMT(result.st_mode) | initial_mode
        fields[5] = created.get(path, gids.get(path.name, gids["staging"]))
        return os.stat_result(fields)

    def track_append(writer_self: hdf5_writer._Hdf5Writer, sample: Sample) -> None:
        nonlocal on_sample
        staging = Path(writer_self._h5.filename).parent
        seen_modes.append(stat.S_IMODE(staging.lstat().st_mode))
        if on_sample is not None:
            callback, on_sample = on_sample, None
            callback()
        if fail_write:
            raise RuntimeError("forced sample failure")
        real_append(writer_self, sample)

    monkeypatch.setattr(hdf5_writer, "mkdtemp", restricted_mkdtemp)
    monkeypatch.setattr(Path, "chmod", intercept_chmod)
    monkeypatch.setattr(Path, "stat", intercept_stat)
    # Python 3.14 no longer routes lstat through stat.
    monkeypatch.setattr(Path, "lstat", lambda path: path.stat(follow_symlinks=False))
    monkeypatch.setattr(hdf5_writer._Hdf5Writer, "append", track_append)
    samples = mocker.spy(build, "iter_episode_samples")
    try:
        for start_mode, mode, match in (
            (0o300, "raise", "chmod blocked"),
            (0o300, "noop", "0o700"),
            (0o2600, "noop", "0o2700"),
            (0o750, "normal", "private"),
        ):
            initial_mode, chmod_mode = start_mode, mode
            with pytest.raises(PermissionError, match=match):
                run_dataprep(build_config)
            samples.assert_not_called()
            assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
            assert set(dataset.parent.iterdir()) == {dataset, sidecar}

        for start_mode, mode, gid, fail_write, end_ts, expected_mode in (
            (0o300, "normal", owner_gid, True, 3, 0o700),
            (0o300, "normal", owner_gid, False, 3, 0o700),
            (0o2600, "normal", owner_gid, False, 2, 0o2700),
            (0o2600, "strip_sgid", foreign_gid, False, 3, 0o700),
        ):
            initial_mode, chmod_mode, gids["output"] = start_mode, mode, gid
            seen_modes.clear()
            build_config.recording_schema.episodes.ranges = [(1, end_ts)]
            if fail_write:
                with pytest.raises(RuntimeError, match="forced sample failure"):
                    run_dataprep(build_config)
                assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
                frames = 2
            else:
                assert run_dataprep(build_config) == dataset
                frames = end_ts
            assert seen_modes == [expected_mode] * (1 if fail_write else frames)
            assert inspect_dataset(dataset)["frames"] == frames
            assert json.loads(sidecar.read_text())["quality_reports"][0]["emitted_frames"] == frames
            assert (dataset.stat().st_gid, sidecar.stat().st_gid) == (owner_gid, owner_gid)
            assert (stat.S_IMODE(dataset.stat().st_mode), stat.S_IMODE(sidecar.stat().st_mode)) == (
                0o640,
                0o600,
            )
            assert set(dataset.parent.iterdir()) == {dataset, sidecar}

        # Files staged after that repair miss the directory's group. Lose either output while
        # reading, then start without it.
        replace = mocker.spy(Path, "replace")
        for missing, kept in ((sidecar, dataset), (dataset, sidecar)):
            missing_bytes, kept_bytes = missing.read_bytes(), kept.read_bytes()
            for change, read in ((missing.unlink, True), (None, False)):
                on_sample = change
                samples.reset_mock()
                with pytest.raises(PermissionError, match="expected group") as caught:
                    run_dataprep(build_config)
                assert missing.name in str(caught.value)
                assert samples.called is read
                assert kept.read_bytes() == kept_bytes
                assert list(dataset.parent.iterdir()) == [kept]
            missing.write_bytes(missing_bytes)

        dataset.unlink()
        sidecar.unlink()
        stream = _samples(1, 2)
        with pytest.raises(PermissionError, match="expected group"):
            write(stream, build_config.output)
        assert len(list(stream)) == 2

        # While reading, the directory can gain or lose setgid, or either staged file be regrouped.
        initial_mode, chmod_mode = 0o2700, "normal"
        for before, after, expected_gid, name in (
            (owner_gid, {"output": foreign_gid}, foreign_gid, sidecar.name),
            (foreign_gid, {"output": owner_gid}, owner_gid, sidecar.name),
            (owner_gid, {dataset.name: foreign_gid}, owner_gid, dataset.name),
            (owner_gid, {sidecar.name: foreign_gid}, owner_gid, sidecar.name),
        ):
            gids = {"output": before, "staging": before}
            on_sample = partial(gids.update, after)
            with pytest.raises(PermissionError, match=f"expected group {expected_gid} .*{name}"):
                run_dataprep(build_config)
        replace.assert_not_called()
        assert not list(dataset.parent.iterdir())

        # A fixed-mode Linux volume can stage a first export, but never a metadata backup.
        with monkeypatch.context() as linux:
            linux.setattr(hdf5_writer, "sys", mocker.Mock(platform="linux"))
            unsupported = mocker.Mock(side_effect=OSError(errno.EOPNOTSUPP, "no ACLs"))
            linux.setattr(os, "getxattr", unsupported, raising=False)
            gids = {"output": owner_gid, "staging": owner_gid}
            initial_mode = 0o755
            samples.reset_mock()
            with pytest.raises(PermissionError, match="private"):
                run_dataprep(build_config)
            samples.assert_not_called()
            chmod_mode = "fixed"
            on_sample = sidecar.touch
            backup = mocker.spy(shutil, "copy2")
            with pytest.raises(FileExistsError):
                run_dataprep(build_config)
            backup.assert_not_called()
            replace.assert_not_called()
            assert list(dataset.parent.iterdir()) == [sidecar]
            sidecar.unlink()

            for start_mode, (late_output, paired) in product(
                (0o700, 0o755), ((dataset, True), (sidecar, True), (dataset, False))
            ):
                initial_mode = start_mode
                seen_modes.clear()
                with pytest.raises(FileExistsError, match=late_output.name):
                    if paired:
                        run_dataprep(build_config)
                    else:
                        write(_samples(1, 2), build_config.output)
                backup.assert_not_called()
                replace.assert_not_called()
                assert list(dataset.parent.iterdir()) == [late_output]
                assert late_output.read_bytes() == b"other export"
                late_output.unlink()
            late_output = None
            assert inspect_dataset(run_dataprep(build_config))["frames"] == 3
            dataset.unlink()
            sidecar.unlink()

        # A grpid mount gives new files the directory's group without setgid.
        initial_mode, chmod_mode = 0o700, "normal"
        gids = {"output": foreign_gid, "staging": foreign_gid}
        assert run_dataprep(build_config) == dataset
        assert set(dataset.parent.iterdir()) == {dataset, sidecar}

        # Rebuilding a pair in another group then needs a chown that can fail.
        previous = dataset.read_bytes(), sidecar.read_bytes()
        mocker.patch.object(os, "chown", side_effect=PermissionError(errno.EPERM, "chown blocked"))
        samples.reset_mock()
        with pytest.raises(PermissionError, match="expected group"):
            run_dataprep(build_config)
        samples.assert_not_called()
        assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
        assert set(dataset.parent.iterdir()) == {dataset, sidecar}
    finally:
        for staging in created:
            if staging.exists():
                real_chmod(staging, 0o700)


@pytest.mark.parametrize("target", ["standalone", "dataset", "sidecar"])
def test_new_output_appears_during_write(
    build_config: DataPrepConfig, mocker: pytest_mock.MockerFixture, target: str
) -> None:
    dataset = build_config.output.path.with_suffix(".hdf5")
    late = dataset.with_suffix(".dimos_meta.json") if target == "sidecar" else dataset

    def samples() -> Iterator[Sample]:
        yield next(_samples())
        late.write_bytes(b"other export")

    backup = mocker.spy(shutil, "copy2")
    with pytest.raises(FileExistsError, match=late.name):
        if target == "standalone":
            write(samples(), build_config.output)
        else:
            mocker.patch.object(build, "iter_episode_samples", return_value=samples())
            run_dataprep(build_config)
    backup.assert_not_called()
    assert list(late.parent.iterdir()) == [late]
    assert late.read_bytes() == b"other export"


@pytest.mark.parametrize("paired", [False, True])
def test_new_file_rechecks_linux_acl(
    build_config: DataPrepConfig, mocker: pytest_mock.MockerFixture, paired: bool
) -> None:
    parent = build_config.output.path.parent
    if paired:
        write(_samples(), build_config.output)  # Only the sidecar will be new.
    before = {path: path.read_bytes() for path in parent.glob("*")}
    default = b"original"

    def samples() -> Iterator[Sample]:
        nonlocal default
        yield next(_samples())
        default = b"different named user"  # Same mode and group, staging keeps the old ACL.

    def access_acl(path: Path, name: str) -> bytes:
        assert name == "system.posix_acl_access"
        return default if path.parent == parent and path not in before else b"original"

    mocker.patch.object(hdf5_writer, "sys", platform="linux")
    mocker.patch.object(os, "getxattr", access_acl, create=True)
    with pytest.raises(PermissionError, match="ACL"):
        if paired:
            mocker.patch.object(build, "iter_episode_samples", return_value=samples())
            run_dataprep(build_config)
        else:
            write(samples(), build_config.output)
    assert {path: path.read_bytes() for path in parent.iterdir()} == before


@pytest.mark.parametrize("fault", ["fstat", "lstat", "replacement"])
def test_interrupted_linux_acl_probe_cleanup(
    tmp_path: Path, mocker: pytest_mock.MockerFixture, fault: str
) -> None:
    interrupt = KeyboardInterrupt()

    def interrupt_acl(probe: Path, name: str) -> bytes:
        if fault == "replacement":
            probe.unlink()
            probe.write_bytes(b"other writer")
        else:
            target = os if fault == "fstat" else Path
            original = getattr(target, fault)

            def fail_once(*args: object) -> os.stat_result:
                setattr(target, fault, original)
                raise OSError(errno.EIO, "probe cleanup")

            mocker.patch.object(target, fault, fail_once)
        raise interrupt

    mocker.patch.object(hdf5_writer, "sys", platform="linux")
    mocker.patch.object(os, "getxattr", interrupt_acl, create=True)
    with pytest.raises(KeyboardInterrupt) as caught:
        write(_samples(1, 1), OutputConfig(format="hdf5", path=tmp_path / "session"))
    assert caught.value is interrupt
    expected = [b"other writer"] if fault == "replacement" else []
    assert [path.read_bytes() for path in tmp_path.iterdir()] == expected


def test_rebuild_truncated_dataset_and_metadata(build_config: DataPrepConfig) -> None:
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    path = run_dataprep(build_config)
    path.write_bytes(path.read_bytes()[:-1])

    build_config.recording_schema.episodes.ranges = [(1, 2)]
    assert run_dataprep(build_config) == path
    with h5py.File(path) as dataset:
        assert dataset.attrs["num_frames"] == 2
        assert dataset["episodes/episode_000000/observation/state"][:, 0].tolist() == [1, 2]
        assert dataset["stats/observation.state"].attrs["count"] == 2
    meta = json.loads(path.with_suffix(".dimos_meta.json").read_text())
    assert meta["quality_reports"][0]["emitted_frames"] == 2


@pytest.mark.parametrize("existing", [False, True])
@pytest.mark.parametrize("target", ["sidecar", "dataset"])
@pytest.mark.parametrize("after", [False, True], ids=["before", "after"])
def test_publish_failure_keeps_dataset_and_sidecar_together(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    existing: bool,
    target: str,
    after: bool,
) -> None:
    if existing:
        build_config.output.path = build_config.output.path.with_name("previous")
    destination = build_config.output.path.with_suffix(".hdf5")
    meta = destination.with_suffix(".dimos_meta.json")
    name = meta.name if target == "sidecar" else destination.name
    if existing:
        run_dataprep(build_config)
        # Exercise a different group where the user belongs to more than one.
        default_group = destination.stat().st_gid
        group = next((gid for gid in os.getgroups() if gid != default_group), default_group)
        for path in destination.parent.iterdir():
            if group != default_group:
                os.chown(path, -1, group)
            path.chmod(0o660 if path == destination else 0o640)
    before = {path: path.read_bytes() for path in destination.parent.glob("*")}
    access = {path: path.stat() for path in before}
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    error: BaseException = KeyboardInterrupt() if after else PermissionError("destination busy")
    _fail_replace(monkeypatch, name, error, after=after)
    with pytest.raises(type(error)) as caught:
        run_dataprep(build_config)

    assert caught.value is error
    if after and name == destination.name:
        assert inspect_dataset(destination)["frames"] == 3
        assert json.loads(meta.read_text())["quality_reports"][0]["emitted_frames"] == 3
        assert set(destination.parent.iterdir()) == {destination, meta}
    else:
        assert {path: path.read_bytes() for path in destination.parent.iterdir()} == before
    for path, previous in access.items():
        current = path.stat()
        assert (current.st_uid, current.st_gid, current.st_mode) == (
            previous.st_uid,
            previous.st_gid,
            previous.st_mode,
        )


@pytest.mark.parametrize(
    "failure",
    [
        "restore",
        "lookup",
        "restore_lookup_before",
        "restore_lookup_after",
        "restore_lookup_interrupt",
    ],
)
def test_failed_rollback_retains_private_metadata_backup(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    mocker: pytest_mock.MockerFixture,
    failure: str,
) -> None:
    build_config.output.metadata = {"robot": "A"}
    destination = run_dataprep(build_config)
    meta = destination.with_suffix(".dimos_meta.json")
    meta.chmod(0o640)
    previous_dataset, previous_meta = destination.read_bytes(), meta.read_bytes()
    previous_access = meta.stat()

    build_config.output.metadata = {"robot": "B"}
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    publish_error = OSError(errno.EIO, "dataset")
    restore_error = OSError(errno.EIO, "restore")
    lookup_error: BaseException = (
        KeyboardInterrupt()
        if failure == "restore_lookup_interrupt"
        else PermissionError(errno.EACCES, "backup lookup")
        if failure.startswith("restore_lookup_")
        else OSError(errno.EIO, "lookup")
    )
    uncertain_restore = failure.startswith("restore_lookup_")
    restored = failure == "restore_lookup_after"
    error_log = mocker.spy(build.logger, "error")

    replace = Path.replace
    real_stat = Path.stat
    failed_staging: list[Path] = []
    restore_called = False

    def fail_replace(source: Path, target: Path) -> Path:
        nonlocal restore_called
        if target.name == destination.name:
            failed_staging.append(source.parent)
            if failure == "lookup":
                scoped.setattr(Path, "replace", replace)
            raise publish_error
        if failed_staging and target.name == meta.name:
            restore_called = True
            scoped.setattr(Path, "replace", replace)
            if restored:
                replace(source, target)
            raise restore_error
        return replace(source, target)

    def fail_staging_stat(path: Path, *, follow_symlinks: bool = True) -> os.stat_result:
        if failed_staging and path.parent == failed_staging[0]:
            if failure == "lookup" or (
                uncertain_restore and restore_called and path.name == "previous.json"
            ):
                raise lookup_error
        return real_stat(path, follow_symlinks=follow_symlinks)

    with monkeypatch.context() as scoped:
        scoped.setattr(Path, "replace", fail_replace)
        if failure != "restore":
            scoped.setattr(Path, "stat", fail_staging_stat)
        expected_exc = KeyboardInterrupt if failure == "restore_lookup_interrupt" else OSError
        with pytest.raises(expected_exc) as caught:
            run_dataprep(build_config)

    assert len(failed_staging) == 1
    staging = failed_staging[0]
    backup = staging / "previous.json"

    assert destination.read_bytes() == previous_dataset
    info = inspect_dataset(destination)
    assert (info["robot"], info["frames"]) == ("A", 2)

    preserved = meta if restored else backup
    assert preserved.read_bytes() == previous_meta
    preserved_access = preserved.stat()
    assert (preserved_access.st_uid, preserved_access.st_gid, preserved_access.st_mode) == (
        previous_access.st_uid,
        previous_access.st_gid,
        previous_access.st_mode,
    )
    if restored:
        assert set(destination.parent.iterdir()) == {destination, meta}
        assert not backup.exists()
    else:
        assert json.loads(meta.read_text())["quality_reports"][0]["emitted_frames"] == 3
        assert set(destination.parent.iterdir()) == {destination, meta, staging}
        assert staging.is_dir() and staging.stat().st_mode & 0o777 == 0o700
        assert list(staging.iterdir()) == [backup]

    cause: BaseException | None = (
        caught.value if failure == "restore_lookup_interrupt" else caught.value.__cause__
    )
    actual_chain: list[BaseException] = []
    while cause is not None:
        actual_chain.append(cause)
        cause = cause.__context__
    expected_chain: list[BaseException] = (
        [lookup_error, restore_error, publish_error]
        if uncertain_restore
        else [restore_error if failure == "restore" else lookup_error, publish_error]
    )
    assert actual_chain == expected_chain
    if failure == "restore_lookup_interrupt":
        error_log.assert_called_once()
        report = error_log.call_args.args[0] % error_log.call_args.args[1:]
    else:
        error_log.assert_not_called()
        report = str(caught.value)

    assert str(destination) in report
    assert str(meta) in report
    assert str(backup) in report
    if uncertain_restore:
        assert "Could not verify restoration" in report
        assert "possible backup" in report
        assert "Failed to restore" not in report
        assert "kept" not in report
    else:
        assert f"previous metadata kept at {backup}" in report
        expected_prefix = (
            "Failed to restore" if failure == "restore" else "Could not verify rollback"
        )
        assert expected_prefix in report

    assert run_dataprep(build_config) == destination
    updated = inspect_dataset(destination)
    assert (updated["robot"], updated["frames"]) == ("B", 3)
    assert json.loads(meta.read_text())["metadata"]["robot"] == "B"
    assert json.loads(meta.read_text())["quality_reports"][0]["emitted_frames"] == 3
    expected_entries = {destination, meta} if restored else {destination, meta, staging}
    assert set(destination.parent.iterdir()) == expected_entries
    if not restored:
        assert backup.read_bytes() == previous_meta


@pytest.mark.parametrize("name", ["pick.hdf5", "pick.dimos_meta.json"])
def test_rebuild_with_access_acl(build_config: DataPrepConfig, name: str) -> None:
    dataset = run_dataprep(build_config)
    protected = dataset.parent / name
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    if sys.platform == "darwin":
        subprocess.run(["/bin/chmod", "+a", "everyone deny execute", protected], check=True)
        before = {path: path.stat().st_ino for path in dataset.parent.iterdir()}
        with pytest.raises(PermissionError, match="ACL"):
            run_dataprep(build_config)
        assert {path: path.stat().st_ino for path in dataset.parent.iterdir()} == before
        assert inspect_dataset(dataset)["frames"] == 2
    else:
        # Linux ACL v2: owner rw, named user r, owning group none, mask rw, other none.
        entries = [(1, 6, -1), (2, 4, 12345), (4, 0, -1), (16, 6, -1), (32, 0, -1)]
        acl = struct.pack("<I", 2) + b"".join(struct.pack("<HHi", *entry) for entry in entries)
        os.setxattr(protected, "system.posix_acl_access", acl)
        run_dataprep(build_config)
        assert os.getxattr(protected, "system.posix_acl_access") == acl
        assert inspect_dataset(dataset)["frames"] == 3


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS quarantine metadata")
def test_rebuild_quarantined_pair(
    build_config: DataPrepConfig, monkeypatch: pytest.MonkeyPatch
) -> None:
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    dataset_label = b"0081;656c11ab;DatasetSource;"
    sidecar_label = b"0081;656c11ac;SidecarSource;"
    for path, mode, label in (
        (dataset, 0o640, dataset_label),
        (sidecar, 0o600, sidecar_label),
    ):
        path.chmod(mode)
        subprocess.run(["/usr/bin/xattr", "-w", "com.apple.quarantine", label, path], check=True)
        subprocess.run(
            ["/usr/bin/xattr", "-w", "com.example.unrelated", "drop-me", path], check=True
        )

    # Paired rebuild retains each file's exact quarantine without copying unrelated xattrs.
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    run_dataprep(build_config)
    assert inspect_dataset(dataset)["frames"] == 3
    assert json.loads(sidecar.read_text())["quality_reports"][0]["emitted_frames"] == 3
    assert dataset.stat().st_mode & 0o777 == 0o640
    assert sidecar.stat().st_mode & 0o777 == 0o600
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label
    assert _read_darwin_xattr(sidecar, "com.apple.quarantine") == sidecar_label
    assert _read_darwin_xattr(dataset, "com.example.unrelated") is None
    assert _read_darwin_xattr(sidecar, "com.example.unrelated") is None

    # Failed dataset rename rolls back the sidecar with its exact quarantine, not a mutated copy.
    previous = dataset.read_bytes(), sidecar.read_bytes()
    _fail_replace(monkeypatch, dataset.name, PermissionError("destination busy"))
    with pytest.raises(PermissionError, match="destination busy"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label
    assert _read_darwin_xattr(sidecar, "com.apple.quarantine") == sidecar_label
    assert sidecar.stat().st_mode & 0o777 == 0o600

    # Direct standalone rebuild retains the dataset's exact quarantine.
    write(_samples(1, 2), build_config.output)
    assert inspect_dataset(dataset)["frames"] == 2
    assert dataset.stat().st_mode & 0o777 == 0o640
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label

    # Removing quarantine from only the sidecar keeps the dataset label and does not leak it.
    subprocess.run(["/usr/bin/xattr", "-d", "com.apple.quarantine", sidecar], check=True)
    run_dataprep(build_config)
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label
    assert _read_darwin_xattr(sidecar, "com.apple.quarantine") is None


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS xattr and ACL errors")
def test_rebuild_without_darwin_xattr_support(
    build_config: DataPrepConfig, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(hdf5_writer._libc, "fgetxattr", _errno_stub(errno.ENOTSUP))
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    dataset.chmod(0o640)
    sidecar.chmod(0o600)

    build_config.recording_schema.episodes.ranges = [(1, 3)]
    assert run_dataprep(build_config) == dataset
    assert inspect_dataset(dataset)["frames"] == 3
    assert json.loads(sidecar.read_text())["quality_reports"][0]["emitted_frames"] == 3
    assert dataset.stat().st_mode & 0o777 == 0o640
    assert sidecar.stat().st_mode & 0o777 == 0o600

    assert write(_samples(1, 2), build_config.output) == dataset
    assert inspect_dataset(dataset)["frames"] == 2
    assert dataset.stat().st_mode & 0o777 == 0o640

    previous = dataset.read_bytes(), sidecar.read_bytes()
    _fail_replace(monkeypatch, dataset.name, PermissionError("destination busy"))
    with pytest.raises(PermissionError, match="destination busy"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert sidecar.stat().st_mode & 0o777 == 0o600
    assert set(dataset.parent.iterdir()) == {dataset, sidecar}


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS xattr and ACL errors")
@pytest.mark.parametrize(
    ("boundary", "code"),
    [
        ("acl_get_fd", errno.EOPNOTSUPP),
        ("acl_get_fd", errno.ENOTSUP),
        ("fgetxattr", errno.EIO),
        ("fgetxattr", errno.EACCES),
        ("fgetxattr", errno.EPERM),
        ("fgetxattr", errno.EOPNOTSUPP),
        ("fgetxattr_value", errno.ENOTSUP),
        ("fgetxattr_retry", errno.ENOTSUP),
        ("fgetxattr_recheck", errno.ENOTSUP),
        ("fgetxattr_recheck_unlabeled", errno.ENOTSUP),
        ("fgetxattr_single_file", errno.ENOTSUP),
        ("fgetxattr_mixed_recheck_sidecar", errno.ENOTSUP),
        ("fgetxattr_mixed_recheck_dataset", errno.ENOTSUP),
        ("fsetxattr", errno.ENOTSUP),
    ],
)
def test_rebuild_rejects_darwin_acl_and_quarantine_errors(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    boundary: str,
    code: int,
) -> None:
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    label = b"0081;656c11ab;DatasetSource;"
    unlabeled = {"acl_get_fd", "fgetxattr", "fgetxattr_recheck_unlabeled"}
    labeled_target = (
        None
        if boundary in unlabeled
        else sidecar
        if boundary == "fgetxattr_mixed_recheck_sidecar"
        else dataset
    )
    if labeled_target is not None:
        subprocess.run(
            ["/usr/bin/xattr", "-w", "com.apple.quarantine", label, labeled_target], check=True
        )
    previous = dataset.read_bytes(), sidecar.read_bytes()
    previous_inodes = dataset.stat().st_ino, sidecar.stat().st_ino
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    size_calls = 0

    if boundary == "acl_get_fd":
        monkeypatch.setattr(hdf5_writer._libc, "fgetxattr", _errno_stub(errno.ENOTSUP))
        monkeypatch.setattr(hdf5_writer._libc, "acl_get_fd", _errno_stub(code, None))
    elif boundary.startswith("fgetxattr_"):
        real_fgetxattr = hdf5_writer._libc.fgetxattr
        dataset_stat = dataset.stat()
        mixed_hits = {
            "fgetxattr_mixed_recheck_sidecar": {1, 2, 3, 4, 5},
            "fgetxattr_mixed_recheck_dataset": {1, 2, 6, 7},
        }.get(boundary)

        def intercept_fgetxattr(
            fd: int, name: bytes, buf: object, size: int, position: int, options: int
        ) -> int:
            nonlocal size_calls
            if mixed_hits is not None:
                if buf is None:
                    size_calls += 1
                    if size_calls in mixed_hits:
                        ctypes.set_errno(code)
                        return -1
                return int(real_fgetxattr(fd, name, buf, size, position, options))
            if os.path.samestat(os.fstat(fd), dataset_stat):
                if buf is None:
                    size_calls += 1
                    if boundary == "fgetxattr_single_file" or (
                        boundary != "fgetxattr_value" and size_calls == 2
                    ):
                        ctypes.set_errno(code)
                        return -1
                elif boundary == "fgetxattr_value":
                    ctypes.set_errno(code)
                    return -1
                elif boundary == "fgetxattr_retry":
                    ctypes.set_errno(errno.ERANGE)
                    return -1
            return int(real_fgetxattr(fd, name, buf, size, position, options))

        monkeypatch.setattr(hdf5_writer._libc, "fgetxattr", intercept_fgetxattr)
    else:
        monkeypatch.setattr(hdf5_writer._libc, boundary, _errno_stub(code))

    with pytest.raises(OSError) as caught:
        run_dataprep(build_config)
    assert caught.value.errno == code
    if boundary in ("fgetxattr_retry", "fgetxattr_recheck", "fgetxattr_recheck_unlabeled"):
        assert size_calls == 2
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert (dataset.stat().st_ino, sidecar.stat().st_ino) == previous_inodes
    if labeled_target is not None:
        assert _read_darwin_xattr(labeled_target, "com.apple.quarantine") == label
    assert set(dataset.parent.iterdir()) == {dataset, sidecar}


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS ACL inheritance")
def test_create_with_inherited_deny(build_config: DataPrepConfig) -> None:
    parent = build_config.output.path.parent
    parent.mkdir()
    rule = "everyone deny chown,file_inherit,directory_inherit,only_inherit"
    subprocess.run(["/bin/chmod", "+a", rule, parent], check=True)

    dataset = run_dataprep(build_config)
    assert inspect_dataset(dataset)["frames"] == 2
    for path in (dataset, dataset.with_suffix(".dimos_meta.json")):
        acl = subprocess.check_output(["/bin/ls", "-ledn", path], text=True)
        assert "inherited deny chown" in acl

    # A later allow entry can expose staging despite the preceding deny.
    grant = "everyone allow list,directory_inherit,only_inherit"
    subprocess.run(["/bin/chmod", "+a", grant, parent], check=True)
    build_config.output.path = parent / "another"
    with pytest.raises(PermissionError, match="ACL"):
        run_dataprep(build_config)
    assert set(parent.iterdir()) == {dataset, dataset.with_suffix(".dimos_meta.json")}


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS ACL inheritance")
@pytest.mark.parametrize("case", ["file_only", "late_sidecar", "late_standalone"])
def test_create_cannot_bypass_inherited_deny(build_config: DataPrepConfig, case: str) -> None:
    parent = build_config.output.path.parent
    parent.mkdir()
    if case == "late_sidecar":
        write(_samples(1, 2), build_config.output)
        build_config.recording_schema.episodes.ranges = [(1, 3)]
    else:
        rule = "everyone deny chown,file_inherit,only_inherit"
        if case == "late_standalone":
            # The staged file already has a deny, but it doesn't cover writes.
            rule += ",directory_inherit"
        subprocess.run(["/bin/chmod", "+a", rule, parent], check=True)
    before = {path: path.read_bytes() for path in parent.iterdir()}

    class RestrictWrites:
        applied = False

        def __float__(self) -> float:
            # The writer converts fps after staging starts, before creating any sidecar.
            assert not list(parent.rglob("*.json"))
            rule = "everyone deny write,file_inherit,directory_inherit,only_inherit"
            subprocess.run(["/bin/chmod", "+a", rule, parent], check=True)
            self.applied = True
            return 1.0

    restriction = RestrictWrites()
    build_config.output.metadata = {"fps": restriction}
    with pytest.raises(PermissionError, match="ACL"):
        if case == "late_standalone":
            write(_samples(), build_config.output)
        else:
            run_dataprep(build_config)
    assert restriction.applied == (case != "file_only")
    assert {path: path.read_bytes() for path in parent.iterdir()} == before


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS directory ACLs and flags")
@pytest.mark.parametrize("kind", ["user", "group"])
def test_unrelated_delete_child_deny_does_not_block_owner_export(
    build_config: DataPrepConfig, monkeypatch: pytest.MonkeyPatch, kind: str
) -> None:
    principal = _unrelated_darwin_principal(kind)
    parent = build_config.output.path.parent
    parent.mkdir()
    subprocess.run(["/bin/chmod", "+a", f"{principal} deny delete_child", parent], check=True)

    dataset = write(_samples(1, 2), build_config.output)
    assert inspect_dataset(dataset)["frames"] == 2
    assert list(parent.iterdir()) == [dataset]

    assert run_dataprep(build_config) == dataset
    sidecar = dataset.with_suffix(".dimos_meta.json")
    assert inspect_dataset(dataset)["frames"] == 2
    assert set(parent.iterdir()) == {dataset, sidecar}

    # Rollback and staging cleanup still succeed when dataset rename fails.
    previous = dataset.read_bytes(), sidecar.read_bytes()
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    _fail_replace(monkeypatch, dataset.name, PermissionError("destination busy"))
    with pytest.raises(PermissionError, match="destination busy"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert set(parent.iterdir()) == {dataset, sidecar}

    # Unrelated principals remain subject to file-inheritance and staging privacy guards.
    subprocess.run(["/bin/chmod", "+a", f"{principal} deny write,file_inherit", parent], check=True)
    with pytest.raises(PermissionError, match="ACL"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous

    subprocess.run(["/bin/chmod", "-N", parent], check=True)
    subprocess.run(
        ["/bin/chmod", "+a", f"{principal} allow list,directory_inherit,only_inherit", parent],
        check=True,
    )
    with pytest.raises(PermissionError, match="ACL"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert set(parent.iterdir()) == {dataset, sidecar}


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS directory ACLs and flags")
@pytest.mark.parametrize(
    ("principal", "restriction", "late"),
    [
        ("everyone", "delete_child", False),
        ("everyone", "delete_child", True),
        ("owner", "delete_child", False),
        ("owner", "delete_child", True),
        ("self", "delete_child", False),
        ("group", "delete_child", False),
        ("unknown", "delete_child", False),
        ("unrelated_mbr_error", "delete_child", False),
        ("everyone", "readattr,directory_inherit,only_inherit", False),
        ("everyone", "readsecurity,directory_inherit,only_inherit", False),
        ("everyone", "uappnd", False),
        ("everyone", "uappnd", True),
    ],
)
def test_rebuild_rejects_directory_blocking_cleanup(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    principal: str,
    restriction: str,
    late: bool,
) -> None:
    # A standalone export has no old sidecar to restore if the dataset rename fails.
    dataset = write(_samples(1, 2), build_config.output)
    previous = dataset.read_bytes()
    build_config.recording_schema.episodes.ranges = [(1, 3)]
    if restriction == "uappnd":
        restore: list[str | Path] = ["/usr/bin/chflags", "nouappnd", dataset.parent]
    else:
        restore = ["/bin/chmod", "-RN", dataset.parent]

    def apply_restriction() -> None:
        if restriction == "uappnd":
            subprocess.run(["/usr/bin/chflags", "uappnd", dataset.parent], check=True)
        elif restriction == "delete_child" and principal in _DARWIN_TEST_QUALIFIERS:
            _set_darwin_deny_delete_child(dataset.parent, _DARWIN_TEST_QUALIFIERS[principal])
        else:
            acl_principal = (
                pwd.getpwuid(os.geteuid()).pw_name
                if principal == "self"
                else _unrelated_darwin_principal("user")
                if principal == "unrelated_mbr_error"
                else principal
            )
            subprocess.run(
                ["/bin/chmod", "+a", f"{acl_principal} deny {restriction}", dataset.parent],
                check=True,
            )

    if principal == "unrelated_mbr_error":
        monkeypatch.setattr(hdf5_writer._libc, "mbr_check_membership", lambda *_: errno.EIO)

    class RestrictParent:
        applied = False

        def __str__(self) -> str:
            apply_restriction()
            self.applied = True
            return restriction

    late_restriction = RestrictParent()
    try:
        if late:
            build_config.output.metadata = {"access": late_restriction}
        else:
            apply_restriction()
        with pytest.raises(PermissionError) as caught:
            run_dataprep(build_config)
    finally:
        subprocess.run(restore, check=True)
    guard_error: BaseException = caught.value
    while guard_error.__context__ is not None:
        guard_error = guard_error.__context__
    assert isinstance(guard_error, PermissionError)
    assert "may prevent rollback or staging cleanup" in str(guard_error)
    assert late_restriction.applied == late
    assert not dataset.with_suffix(".dimos_meta.json").exists()
    assert dataset.read_bytes() == previous
    if not late:  # A late restriction also blocks removal of the staging directory.
        assert list(dataset.parent.iterdir()) == [dataset]
    else:
        leftovers = [path for path in dataset.parent.iterdir() if path != dataset]
        assert leftovers and all(path.is_dir() and not any(path.iterdir()) for path in leftovers)


@pytest.mark.parametrize("name", ["pick.hdf5", "pick.dimos_meta.json"])
def test_build_rejects_output_symlinks(build_config: DataPrepConfig, name: str) -> None:
    directory = build_config.output.path.parent
    directory.mkdir()
    link = directory / name
    target = directory / "other"
    link.symlink_to(target)

    with pytest.raises(FileExistsError):
        run_dataprep(build_config)

    assert link.is_symlink()
    assert list(directory.iterdir()) == [link]


@pytest.mark.parametrize("protected", ["standalone", "dataset", "sidecar"])
def test_read_only_output_preserves_pair(
    build_config: DataPrepConfig, protected: str, tmp_path: Path, mocker: pytest_mock.MockerFixture
) -> None:
    dataset = run_dataprep(build_config)
    sidecar = dataset.with_suffix(".dimos_meta.json")
    read_only = sidecar if protected == "sidecar" else dataset
    read_only.chmod(0o444)
    previous = dataset.read_bytes(), sidecar.read_bytes()
    build_config.recording_schema.episodes.ranges = [(1, 3)]

    if protected == "standalone":
        fallback = OutputConfig(format="hdf5", path=tmp_path / "local.h5")
        write(_samples(1, 3), fallback)
        consumed: list[float] = []

        def frames() -> Iterator[Sample]:
            for sample in _samples(1, 2):
                consumed.append(sample.ts)
                yield sample

        stream = frames()
        with pytest.raises(PermissionError):
            write(stream, build_config.output)
        assert consumed == []
        retry = write(stream, fallback)
        assert inspect_dataset(retry)["frames"] == 2
        with h5py.File(retry, "r") as result:
            np.testing.assert_array_equal(
                result["episodes/episode_000000/observation/state"][:, 0], [0, 1]
            )
    else:
        samples = mocker.spy(build, "iter_episode_samples")
        with pytest.raises(PermissionError):
            run_dataprep(build_config)
        samples.assert_not_called()

    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert read_only.stat().st_mode & 0o777 == 0o444
    assert set(dataset.parent.iterdir()) == {dataset, sidecar}


def test_staging_respects_symlink_before_parent_directory(
    build_config: DataPrepConfig, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    physical = tmp_path / "physical"
    recordings = physical / "recordings"
    recordings.mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    Path("current").symlink_to(recordings, target_is_directory=True)
    build_config.output.path = Path("current/../pick")
    expected = Path("current/../pick.hdf5")
    dataset = physical / "pick.hdf5"
    sidecar = physical / "pick.dimos_meta.json"

    assert write(_samples(), build_config.output) == expected
    assert inspect_dataset(dataset)["frames"] == 6
    assert run_dataprep(build_config) == expected
    assert inspect_dataset(dataset)["frames"] == 2
    assert json.loads(sidecar.read_text())["quality_reports"][0]["emitted_frames"] == 2
    assert set(physical.iterdir()) == {recordings, dataset, sidecar}


def test_relative_output_stays_in_starting_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    output = OutputConfig(format="hdf5", path=Path("session.h5"))
    other = tmp_path / "source" / output.path
    write(_samples(), output.model_copy(update={"path": other}))
    previous = other.read_bytes()

    def samples() -> Iterator[Sample]:
        frames = _samples(n_episodes=1, n_frames=2)
        yield next(frames)
        monkeypatch.chdir(other.parent)
        yield from frames

    assert write(samples(), output) == Path("session.h5")
    assert other.read_bytes() == previous
    assert inspect_dataset(tmp_path / "session.h5")["frames"] == 2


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
