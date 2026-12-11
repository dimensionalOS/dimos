# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
import copy
import hashlib
import io
import os
from pathlib import Path
import subprocess
import tarfile
from threading import Barrier
from typing import Any
from unittest.mock import call
import warnings

from filelock import FileLock, Timeout
from pydantic import TypeAdapter
import pytest
from pytest_mock import MockerFixture
import requests
from requests_mock import Mocker

from dimos.utils import data
from dimos.utils.data import LfsPath, backup_file, resolve_named_path


def _make_backups(dir_path: Path, stem: str, suffix: str, timestamps: list[str]) -> None:
    for ts in timestamps:
        (dir_path / f"{stem}.{ts}{suffix}").write_text(ts)


def test_decompress_archive_keeps_data_and_internal_symlinks(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    archive = tmp_path / "sample.tar.gz"
    target = tmp_path / "data"
    target.mkdir()
    mocker.patch.object(data, "get_data_dir", return_value=target)
    payload = b"robot asset\n"
    with tarfile.open(archive, "w:gz") as tar:
        member = tarfile.TarInfo("sample/model.txt")
        member.size = len(payload)
        member.mode = 0o666
        tar.addfile(member, io.BytesIO(payload))
        link = tarfile.TarInfo("sample/model-link.txt")
        link.type = tarfile.SYMTYPE
        link.linkname = "model.txt"
        tar.addfile(link)

    result = data._decompress_archive(archive)

    assert result == target / "sample"
    assert (result / "model.txt").read_bytes() == payload
    assert (result / "model-link.txt").is_symlink()
    assert (result / "model-link.txt").read_bytes() == payload
    assert (result / "model.txt").stat().st_mode & 0o777 == 0o644
    assert list(target.iterdir()) == [result]


@pytest.mark.parametrize(
    ("name", "member_type", "linkname"),
    [
        ("../escaped", tarfile.REGTYPE, ""),
        ("sample/link", tarfile.SYMTYPE, "../../escaped"),
        ("sample/device", tarfile.CHRTYPE, ""),
    ],
)
def test_decompress_archive_rejects_unsafe_members_and_cleans_staging(
    mocker: MockerFixture, tmp_path: Path, name: str, member_type: bytes, linkname: str
) -> None:
    archive = tmp_path / "sample.tar.gz"
    target = tmp_path / "data"
    target.mkdir()
    mocker.patch.object(data, "get_data_dir", return_value=target)
    with tarfile.open(archive, "w:gz") as tar:
        safe = tarfile.TarInfo("sample/model.txt")
        tar.addfile(safe)
        unsafe = tarfile.TarInfo(name)
        unsafe.type = member_type
        unsafe.linkname = linkname
        tar.addfile(unsafe)

    with pytest.raises(tarfile.FilterError):
        data._decompress_archive(archive)

    assert list(target.iterdir()) == []
    assert not (tmp_path / "escaped").exists()


def test_initialize_git_lfs_configures_only_repository(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    run = mocker.patch.object(data.subprocess, "run")

    data._initialize_git_lfs(tmp_path)

    assert run.call_args_list == [
        call(["git", "--version"], capture_output=True, check=True, text=True),
        call(["git-lfs", "version"], capture_output=True, check=True, text=True),
        call(
            ["git", "lfs", "install", "--local", "--skip-repo"],
            cwd=tmp_path,
            capture_output=True,
            check=False,
            text=True,
        ),
    ]


def test_initialize_git_lfs_ignores_configuration_error(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    install_result = subprocess.CompletedProcess(
        ["git", "lfs", "install", "--local", "--skip-repo"],
        2,
        stderr="unable to write repository config",
    )
    run = mocker.patch.object(data.subprocess, "run", side_effect=[None, None, install_result])

    data._initialize_git_lfs(tmp_path)

    assert run.call_count == 3


def test_pull_lfs_archive_initializes_lfs_before_pull(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    lfs_dir = tmp_path / "data" / ".lfs"
    lfs_dir.mkdir(parents=True)
    archive = lfs_dir / "sample.tar.gz"
    archive.write_text("version https://git-lfs.github.com/spec/v1\n")
    mocker.patch.object(data, "get_project_root", return_value=tmp_path)
    mocker.patch.object(data, "_get_lfs_dir", return_value=lfs_dir)
    initialize = mocker.patch.object(data, "_initialize_git_lfs")
    pull = mocker.patch.object(
        data,
        "_lfs_pull",
        side_effect=lambda *_: archive.write_bytes(b"downloaded archive"),
    )
    steps = mocker.Mock()
    steps.attach_mock(initialize, "initialize")
    steps.attach_mock(pull, "pull")

    result = data._pull_lfs_archive("sample")

    assert result == archive
    assert steps.mock_calls == [
        call.initialize(tmp_path),
        call.pull(archive, tmp_path),
    ]


def test_installed_package_finds_archive_added_after_clone(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    lfs_dir = tmp_path / "data/.lfs"
    lfs_dir.mkdir(parents=True)
    mocker.patch.object(data, "get_project_root", return_value=tmp_path)
    mocker.patch.object(data, "_get_lfs_dir", return_value=lfs_dir)

    def refresh(
        command: list[str], *, cwd: Path, **kwargs: Any
    ) -> subprocess.CompletedProcess[str]:
        assert command == ["git", "pull", "--ff-only", "origin", "main"]
        (cwd / "data/.lfs/sample.tar.gz").write_bytes(b"new archive")
        return subprocess.CompletedProcess(command, 0)

    mocker.patch.object(data.subprocess, "run", side_effect=refresh)

    assert data._pull_lfs_archive("sample").read_bytes() == b"new archive"


def test_source_checkout_missing_archive_does_not_fetch(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path)
    mocker.patch.object(data, "get_project_root", return_value=tmp_path)
    mocker.patch.object(data, "_get_lfs_dir", return_value=tmp_path / "data/.lfs")
    run = mocker.patch.object(data.subprocess, "run")

    with pytest.raises(FileNotFoundError, match="absent"):
        data._pull_lfs_archive("absent")
    run.assert_not_called()


@pytest.fixture
def packaged_data(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> Iterator[Path]:
    """A read-only DIMOS_DATA_DIR. A repository lookup, a lock or a subprocess fails the test."""
    data_dir = tmp_path / "packaged"
    (data_dir / "mujoco_sim").mkdir(parents=True)
    (data_dir / "mujoco_sim" / "unitree_go1_policy.onnx").write_bytes(b"policy")
    (data_dir / "cafe.jpg").write_bytes(b"jpeg")
    read_only = [data_dir / "mujoco_sim", data_dir]
    for path in read_only:
        path.chmod(0o555)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(data_dir))
    for name in ("get_project_root", "FileLock"):
        mocker.patch.object(data, name, side_effect=AssertionError(name))
    mocker.patch.object(data.subprocess, "run", side_effect=AssertionError("subprocess"))
    yield data_dir
    for path in read_only:
        path.chmod(0o755)


def test_relative_data_dir_returns_an_absolute_asset_path(tmp_path, monkeypatch) -> None:
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("DIMOS_DATA_DIR", "packaged")
    asset = tmp_path / "packaged" / "mesh.obj"
    asset.parent.mkdir()
    asset.touch()

    assert data.get_data("mesh.obj") == asset


def test_generated_sibling_redirects_packaged_output_through_a_symlink(
    tmp_path, monkeypatch
) -> None:
    packaged = tmp_path / "packaged"
    (packaged / "nested").mkdir(parents=True)
    alias = tmp_path / "alias"
    alias.symlink_to(packaged, target_is_directory=True)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(packaged))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")
    output = alias / "nested" / "run.rrd"

    path = data.generated_sibling(output)
    path.write_bytes(b"rendered")

    assert path == tmp_path / "state/nested/run.rrd"
    assert not output.exists()
    with pytest.raises(PermissionError, match="DIMOS_DATA_DIR"):
        data.writable_data_path(output)


def test_data_dir_setting_replaces_the_repository_data_directory(packaged_data: Path) -> None:
    assert data.get_data_dir() == packaged_data
    assert data.get_data_dir("mujoco_sim") == packaged_data / "mujoco_sim"


@pytest.mark.parametrize("name", ["cafe.jpg", "mujoco_sim", "mujoco_sim/unitree_go1_policy.onnx"])
def test_data_dir_setting_resolves_names_in_place(packaged_data: Path, name: str) -> None:
    assert data.get_data(name) == packaged_data / name


@pytest.mark.parametrize("name", ["go2_short.db", "mujoco_sim/unitree_g1_policy.onnx"])
def test_data_dir_setting_miss_names_the_request_and_the_directory(
    packaged_data: Path, name: str
) -> None:
    before = sorted(packaged_data.rglob("*"))

    with pytest.raises(FileNotFoundError) as error:
        data.get_data(name)

    assert name in str(error.value)
    assert str(packaged_data) in str(error.value)
    assert sorted(packaged_data.rglob("*")) == before


def test_generated_data_is_written_outside_a_data_dir_setting(packaged_data: Path) -> None:
    assert data.get_generated_data_dir("scene_packages") == data.STATE_DIR / "scene_packages"


def test_generated_data_is_written_to_the_repository_data_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    mocker.patch.object(data, "get_project_root", return_value=tmp_path)

    assert data.get_generated_data_dir("scene_packages") == tmp_path / "data" / "scene_packages"


def test_resolve_named_path_appends_the_suffix_to_a_path(tmp_path: Path) -> None:
    (tmp_path / "premap.map.db").touch()
    assert resolve_named_path(tmp_path / "premap", ".map.db") == tmp_path / "premap.map.db"
    assert resolve_named_path(tmp_path / "premap.map.db", ".map.db") == tmp_path / "premap.map.db"
    assert resolve_named_path("/nowhere/premap", ".map.db") == Path("/nowhere/premap.map.db")


def test_resolve_named_path_without_must_exist_says_where_a_new_file_goes(
    mocker: MockerFixture, tmp_path: Path
) -> None:
    get_data = mocker.patch.object(data, "get_data")
    (tmp_path / "house.map.db").touch()
    # found where it is, and nothing is pulled for one that is missing
    assert resolve_named_path(tmp_path / "house", ".map.db", must_exist=False) == (
        tmp_path / "house.map.db"
    )
    write_root = tmp_path / "write_root"
    write_root.mkdir()
    mocker.patch.object(data, "WRITE_ROOT", write_root)
    created = resolve_named_path("no_such_house", ".map.db", must_exist=False)
    assert created == write_root / "no_such_house.map.db"
    assert resolve_named_path("maps/no_such_house", ".map.db", must_exist=False) == Path(
        "maps/no_such_house.map.db"
    )
    get_data.assert_not_called()
    # and the next run finds by name what this one saved there
    created.touch()
    assert resolve_named_path("no_such_house", ".map.db") == created


def test_resolve_named_path_keeps_a_nested_lfs_name(mocker: MockerFixture) -> None:
    pulled = Path("/lfs/maps/office.map.db")
    get_data = mocker.patch.object(data, "get_data", return_value=pulled)
    assert resolve_named_path("maps/office", ".map.db") == pulled
    get_data.assert_called_once_with("maps/office.map.db")


def test_resolve_named_path_falls_back_to_the_basename(mocker: MockerFixture) -> None:
    pulled = Path("/lfs/not_pulled_yet.db")

    def get_data(name: str) -> Path:
        if name == "not_pulled_yet.db":
            return pulled
        raise FileNotFoundError(name)

    spy = mocker.patch.object(data, "get_data", side_effect=get_data)
    assert resolve_named_path("data/not_pulled_yet", ".db") == pulled
    assert [c.args[0] for c in spy.call_args_list] == [
        "data/not_pulled_yet.db",
        "not_pulled_yet.db",
    ]
    with pytest.raises(FileNotFoundError):
        resolve_named_path("missing", ".db")


def test_backup_file_missing_is_noop(tmp_path: Path) -> None:
    assert backup_file(tmp_path / "nope.db") is None
    assert list(tmp_path.iterdir()) == []


def test_backup_file_renames_with_timestamp(tmp_path: Path) -> None:
    db = tmp_path / "recording_go2.db"
    db.write_text("live")

    backup = backup_file(db)

    assert backup is not None
    assert not db.exists()
    assert backup.exists()
    assert backup.read_text() == "live"
    # name is "<stem>.<14-digit timestamp><suffix>"
    assert backup.parent == tmp_path
    assert backup.suffix == ".db"
    middle = backup.name[len("recording_go2.") : -len(".db")]
    assert len(middle) == 14 and middle.isdigit()


def test_backup_file_prunes_to_keep_last(tmp_path: Path) -> None:
    db = tmp_path / "recording_go2.db"
    # four pre-existing backups, oldest first
    _make_backups(
        tmp_path,
        "recording_go2",
        ".db",
        ["20260101010101", "20260101010102", "20260101010103", "20260101010104"],
    )
    db.write_text("live")

    backup_file(db, keep_last=3)

    remaining = sorted(p.name for p in tmp_path.glob("recording_go2.*.db"))
    # two oldest pruned; two newest pre-existing + the just-created one == 3
    assert len(remaining) == 3
    assert "recording_go2.20260101010101.db" not in remaining
    assert "recording_go2.20260101010102.db" not in remaining
    assert "recording_go2.20260101010103.db" in remaining
    assert "recording_go2.20260101010104.db" in remaining


def test_backup_file_ignores_non_timestamp_siblings(tmp_path: Path) -> None:
    db = tmp_path / "recording_go2.db"
    decoy = tmp_path / "recording_go2.notes.db"  # not a 14-digit timestamp
    other = tmp_path / "other.db"
    decoy.write_text("keep me")
    other.write_text("unrelated")
    _make_backups(tmp_path, "recording_go2", ".db", ["20260101010101", "20260101010102"])
    db.write_text("live")

    backup_file(db, keep_last=1)

    # only real backups are pruned; decoy and unrelated files survive
    assert decoy.exists()
    assert other.exists()
    ts_backups = sorted(p.name for p in tmp_path.glob("recording_go2.*.db") if p.name != decoy.name)
    assert len(ts_backups) == 1


def test_backup_file_keep_last_zero_removes_all(tmp_path: Path) -> None:
    db = tmp_path / "recording_go2.db"
    _make_backups(tmp_path, "recording_go2", ".db", ["20260101010101"])
    db.write_text("live")

    assert backup_file(db, keep_last=0) is None

    assert list(tmp_path.glob("recording_go2.*.db")) == []


@pytest.fixture
def lfs_checkout(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Exercise real LFS pulls in a disposable checkout with its own extracted files."""
    repo = tmp_path / "repo"
    subprocess.run(
        ["git", "clone", "--shared", "--no-checkout", str(data.DIMOS_PROJECT_ROOT), str(repo)],
        check=True,
    )
    monkeypatch.setenv("GIT_LFS_SKIP_SMUDGE", "1")
    subprocess.run(
        [
            "git",
            "checkout",
            "HEAD",
            "--",
            ".gitattributes",
            ".lfsconfig",
            "data/.lfs/cafe.jpg.tar.gz",
            "data/.lfs/ab_lidar_frames.tar.gz",
            "data/.lfs/three_paths.png.tar.gz",
        ],
        cwd=repo,
        check=True,
    )
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    monkeypatch.setattr(data, "DIMOS_PROJECT_ROOT", repo)
    monkeypatch.setattr(data, "get_project_root", lambda: repo)


@pytest.mark.self_hosted
@pytest.mark.usefixtures("lfs_checkout")
def test_pull_file() -> None:
    test_file_name = "cafe.jpg"
    test_file_compressed = data._get_lfs_dir() / (test_file_name + ".tar.gz")
    test_file_decompressed = data.get_data_dir() / test_file_name

    # ensure we have a pointer file from git (small ASCII text file)
    assert test_file_compressed.exists()
    assert test_file_compressed.stat().st_size < 200

    # trigger a data file pull
    assert data.get_data(test_file_name) == test_file_decompressed

    # validate data is received
    assert test_file_compressed.exists()
    assert test_file_decompressed.exists()

    # validate hashes
    with test_file_compressed.open("rb") as f:
        assert test_file_compressed.stat().st_size > 200
        compressed_sha256 = hashlib.sha256(f.read()).hexdigest()
        assert (
            compressed_sha256 == "b8cf30439b41033ccb04b09b9fc8388d18fb544d55b85c155dbf85700b9e7603"
        )

    with test_file_decompressed.open("rb") as f:
        decompressed_sha256 = hashlib.sha256(f.read()).hexdigest()
        assert (
            decompressed_sha256
            == "55d451dde49b05e3ad386fdd4ae9e9378884b8905bff1ca8aaea7d039ff42ddd"
        )


@pytest.mark.self_hosted
@pytest.mark.usefixtures("lfs_checkout")
def test_pull_dir() -> None:
    test_dir_name = "ab_lidar_frames"
    test_dir_compressed = data._get_lfs_dir() / (test_dir_name + ".tar.gz")
    test_dir_decompressed = data.get_data_dir() / test_dir_name

    # ensure we have a pointer file from git (small ASCII text file)
    assert test_dir_compressed.exists()
    assert test_dir_compressed.stat().st_size < 200

    # trigger a data file pull
    assert data.get_data(test_dir_name) == test_dir_decompressed
    assert test_dir_compressed.stat().st_size > 200

    # validate data is received
    assert test_dir_compressed.exists()
    assert test_dir_decompressed.exists()

    for [file, expected_hash] in zip(
        sorted(test_dir_decompressed.iterdir()),
        [
            "6c3aaa9a79853ea4a7453c7db22820980ceb55035777f7460d05a0fa77b3b1b3",
            "456cc2c23f4ffa713b4e0c0d97143c27e48bbe6ef44341197b31ce84b3650e74",
        ],
        strict=False,
    ):
        with file.open("rb") as f:
            sha256 = hashlib.sha256(f.read()).hexdigest()
            assert sha256 == expected_hash


def test_lfs_path_lazy_creation() -> None:
    """Test that creating LfsPath doesn't trigger download."""
    lfs_path = LfsPath("test_data_file")

    # Check that the object is created
    assert isinstance(lfs_path, LfsPath)

    # Check that cache is None (not downloaded yet)
    cache = object.__getattribute__(lfs_path, "_lfs_resolved_cache")
    assert cache is None

    # Check that filename is stored
    filename = object.__getattribute__(lfs_path, "_lfs_filename")
    assert filename == "test_data_file"


@pytest.mark.parametrize("copy_path", [copy.copy, copy.deepcopy])
@pytest.mark.parametrize("resolved", [False, True])
def test_lfs_path_copy_preserves_lazy_resolution(copy_path, resolved, mocker, tmp_path):
    target = tmp_path / "model.urdf"
    target.write_text("<robot/>")
    download = mocker.patch.object(data, "get_data", return_value=target)
    original = LfsPath("robot/model.urdf")
    if resolved:
        assert os.fspath(original) == str(target)
    download.reset_mock()

    copied = copy_path(original)

    assert type(copied) is LfsPath
    assert copied is not original
    download.assert_not_called()
    assert copied.read_text() == "<robot/>"
    assert download.call_count == (0 if resolved else 1)


def test_lfs_path_deepcopy_preserves_shared_references(mocker, tmp_path):
    download = mocker.patch.object(data, "get_data", return_value=tmp_path)
    path = LfsPath("robot/model.urdf")

    first, second = copy.deepcopy([path, path])

    assert first is second
    assert first is not path
    download.assert_not_called()


def test_lfs_path_serialization_introspection_does_not_download(mocker):
    download = mocker.patch.object(data, "get_data", side_effect=AssertionError("Not lazy"))
    path = LfsPath("robot/model.urdf")

    assert not isinstance(path, dict)
    assert TypeAdapter(Any).dump_python(path) is path
    download.assert_not_called()


def test_lfs_path_hash_matches_resolved_path(
    mocker: MockerFixture,
    tmp_path: Path,
) -> None:
    resolved = tmp_path / "model.urdf"
    mocker.patch.object(LfsPath, "_ensure_downloaded", return_value=resolved)

    assert hash(LfsPath("robot_description/model.urdf")) == hash(resolved)


def test_lfs_path_safe_attributes() -> None:
    """Test that safe attributes don't trigger download."""
    lfs_path = LfsPath("test_data_file")

    # Access safe attributes directly
    filename = object.__getattribute__(lfs_path, "_lfs_filename")
    cache = object.__getattribute__(lfs_path, "_lfs_resolved_cache")
    ensure_fn = object.__getattribute__(lfs_path, "_ensure_downloaded")

    # Verify they exist and cache is still None
    assert filename == "test_data_file"
    assert cache is None
    assert callable(ensure_fn)


def test_lfs_path_hashes_as_resolved_path(mocker: MockerFixture, tmp_path: Path) -> None:
    resolved = tmp_path / "model.urdf"
    get_data = mocker.patch.object(data, "get_data", return_value=resolved)

    lfs_path = LfsPath("model/model.urdf")

    assert hash(lfs_path) == hash(resolved)
    get_data.assert_called_once_with("model/model.urdf")


def test_lfs_path_no_download_on_creation() -> None:
    """Test that LfsPath construction doesn't trigger download.

    Path(lfs_path) extracts internal _raw_paths (\".\") and does NOT
    call __fspath__, so it won't trigger download. The correct way to
    convert is Path(str(lfs_path)), which triggers __str__ -> download.
    """
    lfs_path = LfsPath("nonexistent_file")

    # Construction should not trigger download
    cache = object.__getattribute__(lfs_path, "_lfs_resolved_cache")
    assert cache is None

    # Accessing internal LfsPath attributes should not trigger download
    filename = object.__getattribute__(lfs_path, "_lfs_filename")
    assert filename == "nonexistent_file"
    assert cache is None


def test_lfs_path_with_real_file() -> None:
    """Test LfsPath with a real small LFS file."""
    # Use a small existing LFS file
    filename = "three_paths.png"
    lfs_path = LfsPath(filename)

    # Initially, cache should be None
    cache = object.__getattribute__(lfs_path, "_lfs_resolved_cache")
    assert cache is None

    # Access a Path method - this should trigger download
    exists = lfs_path.exists()

    # Now cache should be populated
    cache = object.__getattribute__(lfs_path, "_lfs_resolved_cache")
    assert cache is not None
    assert isinstance(cache, Path)

    # File should exist after download
    assert exists is True

    # Should be able to get file stats
    stat_result = lfs_path.stat()
    assert stat_result.st_size > 0

    # Should be able to read the file
    content = lfs_path.read_bytes()
    assert len(content) > 0

    # Verify it's a PNG file
    assert content.startswith(b"\x89PNG")


@pytest.mark.self_hosted
@pytest.mark.usefixtures("lfs_checkout")
def test_lfs_path_unload_and_reload() -> None:
    """Test unloading and reloading an LFS file."""
    filename = "three_paths.png"
    data_dir = data.get_data_dir()
    file_path = data_dir / filename

    # Create LfsPath
    lfs_path = LfsPath(filename)

    # Verify file doesn't exist yet
    assert not file_path.exists()

    # Access the file - this triggers download
    content_first = lfs_path.read_bytes()
    assert file_path.exists()

    # Get hash of first download
    hash_first = hashlib.sha256(content_first).hexdigest()

    # Now unload (delete the file)
    file_path.unlink()
    assert not file_path.exists()

    # Create a new LfsPath instance for the same file
    lfs_path_2 = LfsPath(filename)

    # Access the file again - should re-download
    content_second = lfs_path_2.read_bytes()
    assert file_path.exists()

    # Get hash of second download
    hash_second = hashlib.sha256(content_second).hexdigest()

    # Hashes should match (same file downloaded)
    assert hash_first == hash_second

    # Content should be identical
    assert content_first == content_second


def test_lfs_path_operations() -> None:
    """Test various Path operations with LfsPath."""
    filename = "three_paths.png"
    lfs_path = LfsPath(filename)

    # Test is_file
    assert lfs_path.is_file() is True
    assert lfs_path.is_dir() is False

    # Test absolute path
    abs_path = lfs_path.absolute()
    assert abs_path.is_absolute()

    # Test resolve
    resolved = lfs_path.resolve()
    assert resolved.is_absolute()

    # Test string conversion
    path_str = str(lfs_path)
    assert isinstance(path_str, str)
    assert filename in path_str

    # Test __fspath__
    fspath_result = os.fspath(lfs_path)
    assert isinstance(fspath_result, str)
    assert filename in fspath_result


def test_lfs_path_division_operator() -> None:
    """Test path division operator with LfsPath."""
    # Use a directory for testing
    lfs_path = LfsPath("three_paths.png")

    # Test truediv - this should trigger download and return resolved path
    result = lfs_path / "subpath"
    assert isinstance(result, Path)

    # The result should be the resolved path with subpath appended
    assert "three_paths.png" in str(result)


def test_lfs_path_multiple_instances() -> None:
    """Test that multiple LfsPath instances for same file work correctly."""
    filename = "three_paths.png"

    # Create two separate instances
    lfs_path_1 = LfsPath(filename)
    lfs_path_2 = LfsPath(filename)

    # Both should start with None cache
    cache_1 = object.__getattribute__(lfs_path_1, "_lfs_resolved_cache")
    cache_2 = object.__getattribute__(lfs_path_2, "_lfs_resolved_cache")
    assert cache_1 is None
    assert cache_2 is None

    # Access file through first instance
    content_1 = lfs_path_1.read_bytes()

    # First instance should have cache
    cache_1 = object.__getattribute__(lfs_path_1, "_lfs_resolved_cache")
    assert cache_1 is not None

    # Second instance cache should still be None (separate instance)
    cache_2 = object.__getattribute__(lfs_path_2, "_lfs_resolved_cache")
    assert cache_2 is None

    # Access through second instance
    content_2 = lfs_path_2.read_bytes()

    # Now second instance should also have cache
    cache_2 = object.__getattribute__(lfs_path_2, "_lfs_resolved_cache")
    assert cache_2 is not None

    # Content should be the same
    assert content_1 == content_2

    # Both caches should point to the same file
    assert cache_1 == cache_2


def test_project_root_serializes_concurrent_clone(tmp_path, mocker):
    data_dir = tmp_path / "data"
    barrier = Barrier(4)
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path / "installed")

    def user_data_dir():
        barrier.wait(timeout=5)
        return data_dir

    def clone(*args, **kwargs):
        with pytest.raises(Timeout), FileLock(data_dir / "repo.lock", timeout=0):
            pass
        (data_dir / "repo" / ".git").mkdir(parents=True)
        (data_dir / "repo" / ".git" / "index").touch()

    mocker.patch.object(data, "_get_user_data_dir", side_effect=user_data_dir)
    run = mocker.patch.object(data.subprocess, "run", side_effect=clone)
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(lambda _: data.get_project_root.__wrapped__(), range(4)))
    assert results == [data_dir / "repo"] * 4
    run.assert_called_once()


@pytest.mark.parametrize(
    ("failure", "reason"),
    [
        (FileNotFoundError(2, "No such file or directory", "git"), "git is not installed"),
        (
            subprocess.CalledProcessError(128, ["git"], stderr="fatal: unable to access\n"),
            "fatal: unable to access",
        ),
    ],
)
def test_project_root_says_an_install_needs_the_repository_when_it_cannot_clone(
    tmp_path: Path, mocker: MockerFixture, failure: Exception, reason: str
) -> None:
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path / "installed")
    mocker.patch.object(data, "_get_user_data_dir", return_value=tmp_path / "data")
    mocker.patch.object(data.subprocess, "run", side_effect=failure)

    with pytest.raises(RuntimeError, match=f"needs the DimOS repository.*{reason}"):
        data.get_project_root.__wrapped__()


def test_project_root_clones_again_after_unfinished_clone(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    repo_dir = tmp_path / "data" / "repo"
    # What a clone stopped while writing files leaves, plus the data directory
    # that the failed run after it creates.
    (repo_dir / ".git").mkdir(parents=True)
    (repo_dir / "README.md").write_text("partial")
    (repo_dir / "data").mkdir()
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path / "installed")
    mocker.patch.object(data, "_get_user_data_dir", return_value=tmp_path / "data")
    mocker.patch.object(data, "_repo_ref", return_value="v1.2.3")

    def clone(*args: Any, **kwargs: Any) -> None:
        assert not repo_dir.exists()  # git only clones into an empty directory
        (repo_dir / ".git").mkdir(parents=True)
        (repo_dir / ".git" / "index").touch()

    run = mocker.patch.object(data.subprocess, "run", side_effect=clone)

    assert data.get_project_root.__wrapped__() == repo_dir
    run.assert_called_once()
    command = run.call_args.args[0]
    assert command[command.index("--branch") + 1] == "v1.2.3"


@pytest.mark.parametrize(("ls_remote_exit", "ref"), [(0, "v1.2.3"), (2, "main")])
def test_repo_ref_is_the_release_tag_only_when_the_version_has_one(
    tmp_path: Path, mocker: MockerFixture, ls_remote_exit: int, ref: str
) -> None:
    (tmp_path / "dimos-1.2.3.dist-info").mkdir()
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path)
    mocker.patch.object(data, "version", return_value="1.2.3")
    run = mocker.patch.object(
        data.subprocess, "run", return_value=subprocess.CompletedProcess([], ls_remote_exit)
    )

    assert data._repo_ref() == ref
    assert run.call_args.args[0][-1] == "refs/tags/v1.2.3"


def test_repo_ref_is_main_for_a_source_tree_without_git(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    (tmp_path / "dimos").mkdir()
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path)
    run = mocker.patch.object(data.subprocess, "run")

    assert data._repo_ref() == "main"
    run.assert_not_called()


# A hash that no archive has. It is not written out, because bin/fetch-test-data and
# test_every_reference_in_the_repository_is_in_the_bucket look for literal references.
_NO_ARCHIVE = "0" * 32


def _archive(files: dict[str, bytes]) -> bytes:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w:gz") as tar:
        for name, payload in files.items():
            member = tarfile.TarInfo(name)
            member.size = len(payload)
            tar.addfile(member, io.BytesIO(payload))
    return buffer.getvalue()


def _publish(requests_mock: Mocker, archive: bytes, reference_hash: str | None = None) -> str:
    """Serve an archive from the bucket URL and return the hash of its reference."""
    reference_hash = reference_hash or hashlib.sha256(archive).hexdigest()[:32]
    requests_mock.get(
        f"{data.DATA_URL}/{reference_hash}.tar.gz",
        content=archive,
        headers={"Content-Length": str(len(archive))},
    )
    return reference_hash


def _datasets(store: Path) -> list[str]:
    """What the store holds. Whether a released lock file stays depends on filelock."""
    return sorted(path.name for path in store.iterdir() if path.suffix != ".lock")


@pytest.fixture
def store(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """An empty store for downloaded datasets, with the settings of get_data at their defaults."""
    for setting in ("DIMOS_DATA_DIR", "DIMOS_DATA_URL", "DIMOS_DATA_MAX_DOWNLOAD_BYTES"):
        monkeypatch.delenv(setting, raising=False)
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path / "store"))
    return tmp_path / "store"


def test_reference_is_downloaded_once_and_unpacked_read_only(
    store: Path, requests_mock: Mocker
) -> None:
    reference_hash = _publish(
        requests_mock, _archive({"walk/lidar/000.pickle": b"frame", "walk/notes.txt": b"notes"})
    )
    unpacked = store / reference_hash

    lidar = data.get_data(f"{reference_hash}/walk/lidar")
    frame = data.get_data(Path(reference_hash) / "walk" / "lidar" / "000.pickle")

    assert lidar == unpacked / "walk" / "lidar"
    assert frame.read_bytes() == b"frame"
    assert data.get_data(reference_hash) == unpacked
    assert requests_mock.call_count == 1
    assert [path.stat().st_mode & 0o222 for path in (unpacked, lidar, frame)] == [0, 0, 0]
    assert _datasets(store) == [reference_hash]


def test_reference_names_a_path_that_its_archive_does_not_hold(
    store: Path, requests_mock: Mocker
) -> None:
    reference_hash = _publish(requests_mock, _archive({"walk/notes.txt": b"notes"}))

    with pytest.raises(FileNotFoundError, match="holds: walk"):
        data.get_data(f"{reference_hash}/wlak/notes.txt")


def test_reference_that_is_not_in_the_bucket(store: Path, requests_mock: Mocker) -> None:
    requests_mock.get(f"{data.DATA_URL}/{_NO_ARCHIVE}.tar.gz", status_code=403)

    with pytest.raises(FileNotFoundError, match="not in the bucket"):
        data.get_data(f"{_NO_ARCHIVE}/walk")

    assert _datasets(store) == []


def test_missing_reference_is_not_replaced_by_other_data_with_its_base_name(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "walk.db").touch()
    monkeypatch.setenv("DIMOS_DATA_DIR", str(tmp_path))

    assert resolve_named_path("elsewhere/walk", ".db") == tmp_path / "walk.db"
    with pytest.raises(FileNotFoundError, match=f"{_NO_ARCHIVE}/walk.db"):
        resolve_named_path(f"{_NO_ARCHIVE}/walk", ".db")


def test_download_with_another_sha256_is_rejected(store: Path, requests_mock: Mocker) -> None:
    _publish(requests_mock, _archive({"walk/notes.txt": b"notes"}), _NO_ARCHIVE)

    with pytest.raises(RuntimeError, match="SHA-256"):
        data.get_data(f"{_NO_ARCHIVE}/walk")

    assert _datasets(store) == []


def test_download_removes_what_a_killed_download_left_in_the_store(
    store: Path, requests_mock: Mocker
) -> None:
    reference_hash = _publish(requests_mock, _archive({"walk/notes.txt": b"notes"}))
    left_behind = store / f".{reference_hash}.unpacking" / "walk"
    left_behind.mkdir(parents=True)
    (left_behind / "half.txt").touch()
    left_behind.chmod(0o555)  # the kill came while the write permission was being removed
    (store / f".{reference_hash}.tar.gz").touch()

    assert data.get_data(f"{reference_hash}/walk/notes.txt").read_bytes() == b"notes"
    assert _datasets(store) == [reference_hash]
    assert [path.name for path in (store / reference_hash / "walk").iterdir()] == ["notes.txt"]


def test_download_resumes_after_a_dropped_connection(
    store: Path, requests_mock: Mocker, mocker: MockerFixture
) -> None:
    payload = os.urandom(4096)
    archive = _archive({"walk/notes.txt": payload})
    reference_hash = hashlib.sha256(archive).hexdigest()[:32]
    received = len(archive) // 2
    requests_mock.get(
        f"{data.DATA_URL}/{reference_hash}.tar.gz",
        [
            # The body ends before the announced length, as when the connection drops.
            {"content": archive[:received], "headers": {"Content-Length": str(len(archive))}},
            {
                "content": archive[received:],
                "status_code": 206,
                "headers": {"Content-Length": str(len(archive) - received)},
            },
        ],
    )
    mocker.patch.object(data.time, "sleep")

    notes = data.get_data(f"{reference_hash}/walk/notes.txt")

    assert notes.read_bytes() == payload
    assert [request.headers.get("Range") for request in requests_mock.request_history] == [
        None,
        f"bytes={received}-",
    ]


def test_concurrent_requests_download_an_archive_once(store: Path, requests_mock: Mocker) -> None:
    reference_hash = _publish(requests_mock, _archive({"walk/notes.txt": b"notes"}))
    barrier = Barrier(4)

    def fetch(_: int) -> Path:
        barrier.wait(timeout=5)
        return data.get_data(f"{reference_hash}/walk")

    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(fetch, range(4)))

    assert results == [store / reference_hash / "walk"] * 4
    assert requests_mock.call_count == 1


def test_download_cap_refuses_a_larger_archive(
    store: Path, requests_mock: Mocker, monkeypatch: pytest.MonkeyPatch
) -> None:
    archive = _archive({"walk/notes.txt": b"notes"})
    reference_hash = _publish(requests_mock, archive)
    monkeypatch.setenv("DIMOS_DATA_MAX_DOWNLOAD_BYTES", str(len(archive) - 1))

    with pytest.raises(RuntimeError, match="self_hosted"):
        data.get_data(f"{reference_hash}/walk")

    assert _datasets(store) == []


def test_data_dir_setting_resolves_a_reference_without_a_download(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, requests_mock: Mocker
) -> None:
    reference = f"{_NO_ARCHIVE}/unitree_office_walk"
    (tmp_path / reference / "lidar").mkdir(parents=True)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(tmp_path))

    assert data.get_data(f"{reference}/lidar") == tmp_path / reference / "lidar"
    with pytest.raises(FileNotFoundError, match=f"{reference}/video.*{tmp_path}"):
        data.get_data(f"{reference}/video")
    assert requests_mock.call_count == 0


def test_downloaded_data_is_read_only_for_the_helpers(
    store: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    recording = store / _NO_ARCHIVE / "go2_short.db"
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")

    assert data.is_packaged_data(recording)
    assert not data.is_packaged_data(tmp_path / "go2_short.db")
    with pytest.raises(PermissionError, match="read-only"):
        data.writable_data_path(recording)
    assert data.generated_sibling(recording.with_suffix(".rrd")) == (
        tmp_path / "state" / _NO_ARCHIVE / "go2_short.rrd"
    )


def test_lfs_name_warns_with_the_reference_that_replaces_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    mocker.patch.object(data, "get_project_root", return_value=tmp_path)
    mocker.patch.object(
        data, "_frozen_references", return_value={"walk": f"{_NO_ARCHIVE}/unitree_office_walk"}
    )
    (tmp_path / "data" / "walk" / "lidar").mkdir(parents=True)
    (tmp_path / "data" / "my_recording").mkdir()

    with pytest.warns(
        DeprecationWarning, match=rf"get_data\('{_NO_ARCHIVE}/unitree_office_walk/lidar'\)"
    ):
        assert data.get_data("walk/lidar") == tmp_path / "data" / "walk" / "lidar"
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert data.get_data("my_recording") == tmp_path / "data" / "my_recording"


def test_frozen_references_are_read_from_the_list_next_to_the_archives(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(data, "_get_lfs_dir", return_value=tmp_path)

    assert data._frozen_references.__wrapped__() == {}

    (tmp_path / "frozen.tsv").write_text(
        f"cafe.jpg\t{_NO_ARCHIVE}/cafe.jpg\ngo2_short.db\t{_NO_ARCHIVE}/go2_short.db\n"
    )
    assert data._frozen_references.__wrapped__() == {
        "cafe.jpg": f"{_NO_ARCHIVE}/cafe.jpg",
        "go2_short.db": f"{_NO_ARCHIVE}/go2_short.db",
    }


# The two tests that ask the real bucket run like the Git LFS server tests of test_lfs.py:
# on the self-hosted runner, so the default suite does not depend on the bucket.
@pytest.mark.self_hosted
def test_reference_downloads_from_the_bucket(store: Path) -> None:
    image = data.get_data("dd0c1e5aa5e8ec856cb471c5ed256c2d/cafe-smol.jpg")

    assert (
        hashlib.sha256(image.read_bytes()).hexdigest()
        == "cab93b0e89f50175156075918053004fbf1dc13e311fadf7fcd7bc51a1e194b4"
    )


@pytest.mark.self_hosted
def test_every_reference_in_the_repository_is_in_the_bucket() -> None:
    """A typo in a hash, or an archive that was never published, fails here."""
    lines = subprocess.run(
        # Without the pathspec, git would read every pulled archive in data/.lfs/.
        ["git", "grep", "-hIE", "[0-9a-f]{32}/", "--", ":!data/.lfs/*.tar.gz"],
        cwd=data.DIMOS_PROJECT_ROOT,
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    hashes = {reference.split("/")[0] for reference in data.REFERENCE_PATTERN.findall(lines)}

    with requests.Session() as session:
        missing = sorted(
            reference_hash
            for reference_hash in hashes
            if session.head(f"{data.DATA_URL}/{reference_hash}.tar.gz", timeout=30).status_code
            != 200
        )

    assert hashes
    assert missing == []
