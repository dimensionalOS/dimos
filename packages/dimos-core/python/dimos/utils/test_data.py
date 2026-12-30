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

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
import copy
import hashlib
import io
import os
from pathlib import Path
import subprocess
import tarfile
from threading import Barrier, Event
from typing import Any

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


def test_generated_data_is_written_to_the_data_directory_of_a_checkout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path)
    mocker.patch.object(data, "IS_CHECKOUT", True)

    assert data.get_generated_data_dir("scene_packages") == tmp_path / "data" / "scene_packages"


def test_installed_package_keeps_local_data_in_the_state_directory_without_a_clone(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    mocker.patch.object(data, "IS_CHECKOUT", False)
    mocker.patch.object(data, "_get_user_data_dir", return_value=tmp_path)
    mocker.patch.object(data, "get_project_root", side_effect=AssertionError("clone"))

    assert data.get_generated_data_dir("scene_packages") == data.STATE_DIR / "scene_packages"
    with pytest.raises(FileNotFoundError, match="named by its reference"):
        data.get_data("no_such_recording.db")


def test_installed_package_reuses_existing_generated_data(tmp_path, monkeypatch):
    legacy = tmp_path / "repo" / "data"
    (legacy / "walk").mkdir(parents=True)
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    monkeypatch.setattr(data, "IS_CHECKOUT", False)
    monkeypatch.setattr(data, "_get_user_data_dir", lambda: tmp_path)

    assert data.get_data("walk") == data.get_generated_data_dir("walk") == legacy / "walk"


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


def test_resolve_named_path_keeps_a_nested_name(mocker: MockerFixture) -> None:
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
    filename = "2265ddd76bfb70e7ac44f2158dc0d16e/three_paths.png"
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


def test_lfs_path_operations() -> None:
    """Test various Path operations with LfsPath."""
    filename = "2265ddd76bfb70e7ac44f2158dc0d16e/three_paths.png"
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
    lfs_path = LfsPath("ab4efaf5d7d4303424868fecaf100833/ab_lidar_frames")

    result = lfs_path / "a.pickle"
    assert isinstance(result, Path)

    # Resolving the result downloads the dataset and gives the file inside it
    assert str(result).endswith("ab_lidar_frames/a.pickle")
    assert result.is_file()


def test_lfs_path_multiple_instances() -> None:
    """Test that multiple LfsPath instances for same file work correctly."""
    filename = "2265ddd76bfb70e7ac44f2158dc0d16e/three_paths.png"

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
        with pytest.raises(Timeout), FileLock(data_dir / "repo-main.lock", timeout=0):
            pass
        (data_dir / "repo-main" / ".git").mkdir(parents=True)
        (data_dir / "repo-main" / ".git" / "index").touch()

    mocker.patch.object(data, "_get_user_data_dir", side_effect=user_data_dir)
    run = mocker.patch.object(data.subprocess, "run", side_effect=clone)
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(lambda _: data.get_project_root.__wrapped__(), range(4)))
    assert results == [data_dir / "repo-main"] * 4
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


def _install(tmp_path: Path, mocker: MockerFixture, release: str) -> None:
    """Install a wheel of dimos-core at version ``release``, in place of the one before."""
    site_packages = tmp_path / "site-packages"
    for dist_info in site_packages.glob("dimos_core-*.dist-info"):
        dist_info.rmdir()
    (site_packages / f"dimos_core-{release}.dist-info").mkdir(parents=True)
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", site_packages)
    mocker.patch.object(data, "version", side_effect={"dimos-core": release}.__getitem__)
    mocker.patch.object(data, "_get_user_data_dir", return_value=tmp_path / "data")


def _git(tags: set[str]) -> Callable[..., subprocess.CompletedProcess[str]]:
    """Stand in for git, with a remote that has ``tags``. A clone only writes .git/index."""

    def run(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
        if command[1] == "ls-remote":
            found = command[-1].removeprefix("refs/tags/") in tags
            return subprocess.CompletedProcess(command, 0 if found else 2)
        (Path(command[-1]) / ".git").mkdir(parents=True)  # git only clones into an empty folder
        (Path(command[-1]) / ".git" / "index").touch()
        return subprocess.CompletedProcess(command, 0)

    return run


def test_installed_release_clones_its_tag_into_the_folder_of_its_version(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    repo_dir = tmp_path / "data" / "repo-1.2.3"
    _install(tmp_path, mocker, "1.2.3")
    mocker.patch.object(data, "IS_CHECKOUT", False)
    run = mocker.patch.object(data.subprocess, "run", side_effect=_git({"v1.2.3"}))

    assert not data.has_project_root()
    assert data.get_project_root.__wrapped__() == repo_dir
    assert data.has_project_root()
    assert [call.args[0] for call in run.call_args_list] == [
        ["git", "ls-remote", "--exit-code", "--tags", data._REPO_URL, "refs/tags/v1.2.3"],
        ["git", "clone", "--depth", "1", "--branch", "v1.2.3", data._REPO_URL, str(repo_dir)],
    ]
    assert run.call_args.kwargs["env"]["GIT_LFS_SKIP_SMUDGE"] == "1"


def test_upgrade_clones_the_new_tag_and_leaves_older_clones_alone(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    data_dir = tmp_path / "data"
    # The one folder that 0.0.16.post1 and older releases cloned into.
    (data_dir / "repo" / ".git").mkdir(parents=True)
    (data_dir / "repo" / ".git" / "index").touch()
    run = mocker.patch.object(data.subprocess, "run", side_effect=_git({"v1.2.3", "v1.2.4"}))
    _install(tmp_path, mocker, "1.2.3")
    data.get_project_root.__wrapped__()
    (data_dir / "repo-1.2.3" / "built").touch()
    _install(tmp_path, mocker, "1.2.4")
    run.reset_mock()

    assert data.get_project_root.__wrapped__() == data_dir / "repo-1.2.4"
    assert run.call_args.args[0][5:] == ["v1.2.4", data._REPO_URL, str(data_dir / "repo-1.2.4")]
    assert sorted(path.name for path in (data_dir / "repo-1.2.3").iterdir()) == [".git", "built"]
    assert [path.name for path in (data_dir / "repo").iterdir()] == [".git"]

    run.reset_mock()
    assert data.get_project_root.__wrapped__() == data_dir / "repo-1.2.4"
    run.assert_not_called()  # an existing clone needs no network


def test_the_clone_of_another_release_is_not_the_project_root(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(data, "IS_CHECKOUT", False)
    mocker.patch.object(data.subprocess, "run", side_effect=_git({"v1.2.3"}))
    _install(tmp_path, mocker, "1.2.3")
    data.get_project_root.__wrapped__()
    assert data.has_project_root()

    # The next version looks up its tag and clones it, so its repository is not there yet.
    _install(tmp_path, mocker, "1.2.4")
    assert not data.has_project_root()
    # It has no tag, so it runs from the clone of main.
    assert data.get_project_root.__wrapped__() == tmp_path / "data" / "repo-main"
    assert data.has_project_root()


def test_version_without_a_tag_uses_the_clone_of_main_until_its_tag_exists(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    data_dir = tmp_path / "data"
    tags: set[str] = set()
    _install(tmp_path, mocker, "1.2.3")
    run = mocker.patch.object(data.subprocess, "run", side_effect=_git(tags))
    logger = mocker.patch.object(data, "logger")

    assert data.get_project_root.__wrapped__() == data_dir / "repo-main"
    assert run.call_args.args[0][5] == "main"
    logger.warning.assert_called_once_with(mocker.ANY, tag="v1.2.3")

    tags.add("v1.2.3")  # the release workflow pushes the tag after the upload to PyPI
    assert data.get_project_root.__wrapped__() == data_dir / "repo-1.2.3"
    assert run.call_args.args[0][5] == "v1.2.3"
    assert data._is_clone(data_dir / "repo-main")


def _unreachable(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
    return subprocess.CompletedProcess(command, 128, stderr="fatal: unable to access\n")


def _stalled(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
    raise subprocess.TimeoutExpired(command, kwargs["timeout"])


@pytest.mark.parametrize(
    ("git", "reason"),
    [(_unreachable, "fatal: unable to access"), (_stalled, "timed out after 30 seconds")],
)
def test_installed_version_uses_the_clone_of_main_when_it_cannot_look_up_its_tag(
    tmp_path: Path,
    mocker: MockerFixture,
    git: Callable[..., subprocess.CompletedProcess[str]],
    reason: str,
) -> None:
    main_dir = tmp_path / "data" / "repo-main"
    _install(tmp_path, mocker, "1.2.3")
    mocker.patch.object(data.subprocess, "run", side_effect=git)
    logger = mocker.patch.object(data, "logger")

    with pytest.raises(RuntimeError, match=f"needs the DimOS repository.*{reason}"):
        data.get_project_root.__wrapped__()

    (main_dir / ".git").mkdir(parents=True)
    (main_dir / ".git" / "index").touch()
    assert data.get_project_root.__wrapped__() == main_dir
    assert logger.warning.call_args.kwargs["tag"] == "v1.2.3"
    assert reason in logger.warning.call_args.kwargs["error"]


def test_a_clone_does_not_block_other_versions(tmp_path: Path, mocker: MockerFixture) -> None:
    data_dir = tmp_path / "data"
    (data_dir / "repo-1.0" / ".git").mkdir(parents=True)
    (data_dir / "repo-1.0" / ".git" / "index").touch()
    cloning, resume = Event(), Event()
    git = _git({"v1.0", "v1.1", "v2.0"})

    def slow_git(command: list[str], **kwargs: Any) -> subprocess.CompletedProcess[str]:
        if command[1:2] == ["clone"] and "v2.0" in command:
            cloning.set()
            assert resume.wait(timeout=5)
        return git(command, **kwargs)

    mocker.patch.object(data.subprocess, "run", side_effect=slow_git)
    _install(tmp_path, mocker, "2.0")
    with ThreadPoolExecutor(max_workers=1) as pool:
        upgrade = pool.submit(data.get_project_root.__wrapped__)
        assert cloning.wait(timeout=5)
        _install(tmp_path, mocker, "1.0")
        assert data.get_project_root.__wrapped__() == data_dir / "repo-1.0"
        _install(tmp_path, mocker, "1.1")
        assert data.get_project_root.__wrapped__() == data_dir / "repo-1.1"
        resume.set()
        assert upgrade.result() == data_dir / "repo-2.0"


def test_source_tree_without_git_clones_main_without_asking_for_a_tag(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    (tmp_path / "installed" / "dimos").mkdir(parents=True)
    mocker.patch.object(data, "DIMOS_PROJECT_ROOT", tmp_path / "installed")
    mocker.patch.object(data, "_get_user_data_dir", return_value=tmp_path / "data")
    run = mocker.patch.object(data.subprocess, "run", side_effect=_git(set()))

    assert data.get_project_root.__wrapped__() == tmp_path / "data" / "repo-main"
    run.assert_called_once()
    assert run.call_args.args[0][1:6] == ["clone", "--depth", "1", "--branch", "main"]


def test_project_root_clones_again_after_unfinished_clone(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    repo_dir = tmp_path / "data" / "repo-1.2.3"
    # What a clone stopped while writing files leaves, plus the data directory
    # that the failed run after it creates.
    (repo_dir / ".git").mkdir(parents=True)
    (repo_dir / "README.md").write_text("partial")
    (repo_dir / "data").mkdir()
    _install(tmp_path, mocker, "1.2.3")
    mocker.patch.object(data.subprocess, "run", side_effect=_git({"v1.2.3"}))

    assert data.get_project_root.__wrapped__() == repo_dir
    assert [path.name for path in repo_dir.iterdir()] == [".git"]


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
def store(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture) -> Path:
    """An empty store for downloaded datasets, with the settings of get_data at their defaults.

    A clone of the repository fails the test. A reference needs none.
    """
    for setting in ("DIMOS_DATA_DIR", "DIMOS_DATA_URL", "DIMOS_DATA_MAX_DOWNLOAD_BYTES"):
        monkeypatch.delenv(setting, raising=False)
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path / "store"))
    mocker.patch.object(data, "get_project_root", side_effect=AssertionError("clone"))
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


@pytest.mark.parametrize(
    ("name", "member_type", "linkname"),
    [
        ("../escaped", tarfile.REGTYPE, ""),
        ("walk/link", tarfile.SYMTYPE, "../../escaped"),
        ("walk/device", tarfile.CHRTYPE, ""),
    ],
)
def test_archive_with_an_unsafe_member_is_not_unpacked(
    store: Path, requests_mock: Mocker, name: str, member_type: bytes, linkname: str
) -> None:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w:gz") as tar:
        tar.addfile(tarfile.TarInfo("walk/notes.txt"))
        unsafe = tarfile.TarInfo(name)
        unsafe.type = member_type
        unsafe.linkname = linkname
        tar.addfile(unsafe)
    reference_hash = _publish(requests_mock, buffer.getvalue())

    with pytest.raises(tarfile.FilterError):
        data.get_data(f"{reference_hash}/walk")

    assert _datasets(store) == []
    assert not (store.parent / "escaped").exists()


@pytest.mark.parametrize("supports_range", [True, False])
def test_download_resumes_after_a_dropped_connection(
    store: Path, requests_mock: Mocker, mocker: MockerFixture, supports_range: bool
) -> None:
    payload = os.urandom(4096)
    archive = _archive({"walk/notes.txt": payload})
    reference_hash = hashlib.sha256(archive).hexdigest()[:32]
    received = len(archive) // 2
    total = len(archive)
    retry = (
        {
            "content": archive[received:],
            "status_code": 206,
            "headers": {
                "Content-Length": str(total - received),
                "Content-Range": f"bytes {received}-{total - 1}/{total}",
            },
        }
        if supports_range
        else {"content": archive, "headers": {"Content-Length": str(total)}}
    )
    requests_mock.get(
        f"{data.DATA_URL}/{reference_hash}.tar.gz",
        [
            {"content": archive[:received], "headers": {"Content-Length": str(total)}},
            # A misaligned Range response must be discarded before retrying.
            {
                "content": b"wrong",
                "status_code": 206,
                "headers": {"Content-Range": f"bytes 0-4/{total}"},
            },
            retry,
        ],
    )
    mocker.patch.object(data.time, "sleep")

    notes = data.get_data(f"{reference_hash}/walk/notes.txt")

    assert notes.read_bytes() == payload
    assert [request.headers.get("Range") for request in requests_mock.request_history] == [
        None,
        f"bytes={received}-",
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


@pytest.mark.parametrize("setting", ["DIMOS_DATA_DIR", "DIMOS_DATA_CACHE"])
def test_reference_must_stay_inside_its_archive(tmp_path, monkeypatch, setting):
    root = tmp_path / _NO_ARCHIVE
    root.mkdir()
    outside = tmp_path / "other"
    outside.touch()
    (root / "link").symlink_to(outside)
    monkeypatch.delenv("DIMOS_DATA_DIR", raising=False)
    monkeypatch.setenv(setting, str(tmp_path))

    try:
        for member in ("../other", "link"):
            with pytest.raises(ValueError, match="leaves its archive"):
                data.get_data(f"{_NO_ARCHIVE}/{member}")
    finally:
        # An installed archive is read-only, so pytest could not clean it up.
        root.chmod(0o755)


def test_packaged_reference_can_use_a_linked_hash_directory(tmp_path, monkeypatch):
    package = tmp_path / "package"
    package.mkdir()
    archive = tmp_path / "unpacked"
    archive.mkdir()
    (archive / "walk.db").touch()
    (package / _NO_ARCHIVE).symlink_to(archive)
    monkeypatch.setenv("DIMOS_DATA_DIR", str(package))
    monkeypatch.setattr(data, "STATE_DIR", tmp_path / "state")

    recording = data.get_data(f"{_NO_ARCHIVE}/walk.db")

    assert recording.resolve() == archive / "walk.db"
    assert data.is_packaged_data(recording)
    assert data.generated_sibling(recording) == tmp_path / "state" / _NO_ARCHIVE / "walk.db"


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
        ["git", "grep", "-hIE", "[0-9a-f]{32}/"],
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


def test_a_stored_archive_left_writable_by_a_stopped_fetch_is_made_read_only_without_fetching(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path))
    monkeypatch.setattr(data.sys, "platform", "darwin")
    fetch = mocker.patch.object(data, "_fetch_archive")
    unpacked = tmp_path / "abc123"
    unpacked.mkdir()
    (unpacked / "scene.usda").write_text("#usda 1.0\n")
    assert data._get_stored_data(Path("abc123/scene.usda"), None).read_text() == "#usda 1.0\n"
    assert not unpacked.stat().st_mode & 0o222
    fetch.assert_not_called()
    # So pytest can clean it up.
    unpacked.chmod(0o755)


def test_a_linked_stored_archive_is_used_as_it_is(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path / "store"))
    fetch = mocker.patch.object(data, "_fetch_archive")
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    (elsewhere / "scene.usda").write_text("#usda 1.0\n")
    (tmp_path / "store").mkdir()
    (tmp_path / "store" / "abc123").symlink_to(elsewhere)
    assert data._get_stored_data(Path("abc123/scene.usda"), None).read_text() == "#usda 1.0\n"
    assert elsewhere.stat().st_mode & 0o200
    fetch.assert_not_called()


@pytest.mark.parametrize("platform", ["darwin", "linux"])
def test_a_stored_archive_another_user_owns_is_read_as_it_is(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture, platform: str
) -> None:
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path))
    monkeypatch.setattr(data.sys, "platform", platform)
    monkeypatch.setattr(data.os, "getuid", lambda: os.stat(tmp_path).st_uid + 1)
    fetch = mocker.patch.object(data, "_fetch_archive")
    unpacked = tmp_path / "abc123"
    unpacked.mkdir(mode=0o755)
    (unpacked / "scene.usda").write_text("#usda 1.0\n")
    chmod = mocker.spy(Path, "chmod")
    assert data._get_stored_data(Path("abc123/scene.usda"), None).read_text() == "#usda 1.0\n"
    chmod.assert_not_called()
    fetch.assert_not_called()


def test_an_install_stopped_while_waiting_for_the_lock_is_still_made_read_only(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("DIMOS_DATA_CACHE", str(tmp_path))
    monkeypatch.setattr(data.sys, "platform", "darwin")
    fetch = mocker.patch.object(data, "_fetch_archive")
    unpacked = tmp_path / "abc123"

    class StoppedFetcher:
        """The lock another fetcher held: it renamed the archive into place, then stopped before its chmod."""

        def __init__(self, *_: object) -> None:
            pass

        def __enter__(self) -> None:
            unpacked.mkdir(mode=0o755)
            (unpacked / "scene.usda").write_text("#usda 1.0\n")

        def __exit__(self, *_: object) -> None:
            pass

    mocker.patch.object(data, "FileLock", StoppedFetcher)
    try:
        assert data._get_stored_data(Path("abc123/scene.usda"), None).read_text() == "#usda 1.0\n"
        assert not unpacked.stat().st_mode & 0o222
        fetch.assert_not_called()
    finally:
        # So pytest can clean it up.
        unpacked.chmod(0o755)
