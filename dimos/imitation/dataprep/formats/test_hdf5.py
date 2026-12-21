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
from contextlib import closing
import ctypes
import errno
from itertools import chain
import json
import os
from pathlib import Path
import struct
import subprocess
import sys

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
    import pwd


def _read_darwin_xattr(path: Path, name: str) -> bytes | None:
    result = subprocess.run(["/usr/bin/xattr", "-px", name, path], capture_output=True, text=True)
    if result.returncode != 0:
        return None
    return bytes.fromhex(result.stdout)


def _set_unknown_uuid_deny_delete_child(path: Path) -> None:
    libc = ctypes.CDLL(None, use_errno=True)
    libc.acl_init.restype = ctypes.c_void_p
    acl = ctypes.c_void_p(libc.acl_init(1))
    assert acl
    try:
        entry = ctypes.c_void_p()
        assert libc.acl_create_entry(ctypes.byref(acl), ctypes.byref(entry)) == 0
        assert libc.acl_set_tag_type(entry, 2) == 0  # ACL_EXTENDED_DENY
        unknown_uuid = (ctypes.c_char * 16).from_buffer_copy(
            bytes.fromhex("11111111222233334444555555555555")
        )
        assert libc.acl_set_qualifier(entry, unknown_uuid) == 0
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
@pytest.mark.parametrize("name", ["pick.dimos_meta.json", "pick.hdf5"])
@pytest.mark.parametrize("after", [False, True], ids=["before", "after"])
def test_publish_failure_keeps_dataset_and_sidecar_together(
    build_config: DataPrepConfig,
    monkeypatch: pytest.MonkeyPatch,
    existing: bool,
    name: str,
    after: bool,
) -> None:
    destination = build_config.output.path.with_suffix(".hdf5")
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
    replace = Path.replace
    error = KeyboardInterrupt() if after else PermissionError("destination busy")

    def fail_publish(source: Path, target: Path) -> Path:
        if target.name != name:
            return replace(source, target)
        monkeypatch.setattr(Path, "replace", replace)  # Let rollback proceed.
        if after:
            replace(source, target)
        raise error

    monkeypatch.setattr(Path, "replace", fail_publish)
    with pytest.raises(type(error)) as caught:
        run_dataprep(build_config)

    assert caught.value is error
    if after and name == destination.name:
        meta = destination.with_suffix(".dimos_meta.json")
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

    # Direct standalone rebuild retains the dataset's exact quarantine.
    write(_samples(1, 2), build_config.output)
    assert inspect_dataset(dataset)["frames"] == 2
    assert dataset.stat().st_mode & 0o777 == 0o640
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label

    # Failed dataset rename rolls back the sidecar with its exact quarantine, not a mutated copy.
    previous = dataset.read_bytes(), sidecar.read_bytes()
    replace = Path.replace

    def fail_dataset(source: Path, target: Path) -> Path:
        if target.name != dataset.name:
            return replace(source, target)
        monkeypatch.setattr(Path, "replace", replace)
        raise PermissionError("destination busy")

    monkeypatch.setattr(Path, "replace", fail_dataset)
    with pytest.raises(PermissionError, match="destination busy"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label
    assert _read_darwin_xattr(sidecar, "com.apple.quarantine") == sidecar_label
    assert sidecar.stat().st_mode & 0o777 == 0o600

    # Removing quarantine from only the sidecar keeps the dataset label and does not leak it.
    subprocess.run(["/usr/bin/xattr", "-d", "com.apple.quarantine", sidecar], check=True)
    run_dataprep(build_config)
    assert _read_darwin_xattr(dataset, "com.apple.quarantine") == dataset_label
    assert _read_darwin_xattr(sidecar, "com.apple.quarantine") is None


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
def test_guest_delete_child_deny_does_not_block_owner_export(
    build_config: DataPrepConfig, monkeypatch: pytest.MonkeyPatch
) -> None:
    parent = build_config.output.path.parent
    parent.mkdir()
    subprocess.run(["/bin/chmod", "+a", "guest deny delete_child", parent], check=True)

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
    replace = Path.replace

    def fail_dataset(source: Path, target: Path) -> Path:
        if target.name != dataset.name:
            return replace(source, target)
        monkeypatch.setattr(Path, "replace", replace)
        raise PermissionError("destination busy")

    monkeypatch.setattr(Path, "replace", fail_dataset)
    with pytest.raises(PermissionError, match="destination busy"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous
    assert set(parent.iterdir()) == {dataset, sidecar}

    # Unrelated principals remain subject to file-inheritance and staging privacy guards.
    subprocess.run(["/bin/chmod", "+a", "guest deny write,file_inherit", parent], check=True)
    with pytest.raises(PermissionError, match="ACL"):
        run_dataprep(build_config)
    assert (dataset.read_bytes(), sidecar.read_bytes()) == previous

    subprocess.run(["/bin/chmod", "-N", parent], check=True)
    subprocess.run(
        ["/bin/chmod", "+a", "guest allow list,directory_inherit,only_inherit", parent], check=True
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
        ("guest_mbr_error", "delete_child", False),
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
        elif principal == "unknown":
            _set_unknown_uuid_deny_delete_child(dataset.parent)
        else:
            acl_principal = (
                pwd.getpwuid(os.geteuid()).pw_name
                if principal == "self"
                else "guest"
                if principal == "guest_mbr_error"
                else principal
            )
            subprocess.run(
                ["/bin/chmod", "+a", f"{acl_principal} deny {restriction}", dataset.parent],
                check=True,
            )

    if principal == "guest_mbr_error":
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
        with pytest.raises(PermissionError):
            run_dataprep(build_config)
    finally:
        subprocess.run(restore, check=True)
    assert late_restriction.applied == late
    assert not dataset.with_suffix(".dimos_meta.json").exists()
    assert dataset.read_bytes() == previous
    if not late:  # A late restriction also blocks removal of the staging directory.
        assert list(dataset.parent.iterdir()) == [dataset]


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
