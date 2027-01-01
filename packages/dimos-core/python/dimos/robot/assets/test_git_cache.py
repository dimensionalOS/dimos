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

"""Regression tests for safe refreshes of Git-backed robot assets."""

from pathlib import Path

from git import Repo
import pytest
from structlog.testing import capture_logs

from dimos.robot.assets.git_cache import GitAssetCache, GitAssetCacheWarning


def _make_remote(tmp_path: Path) -> tuple[Path, Repo]:
    remote_path = tmp_path / "remote.git"
    Repo.init(remote_path, bare=True)
    author = Repo.clone_from(remote_path, tmp_path / "author")
    author.git.checkout("-b", "main")
    author.config_writer().set_value("user", "name", "Test Author").set_value(
        "user", "email", "author@example.com"
    ).release()
    (Path(author.working_tree_dir or "") / "model.urdf").write_text("initial")
    author.index.add(["model.urdf"])
    author.index.commit("initial")
    author.git.push("--set-upstream", "origin", "main")
    return remote_path, author


def test_the_first_clone_is_logged_and_a_cached_checkout_is_not(tmp_path: Path) -> None:
    remote_path, _ = _make_remote(tmp_path)
    cache = GitAssetCache(tmp_path / "cache")

    with capture_logs() as logs:
        checkout = cache.resolve(str(remote_path), "main")
        cache.resolve(str(remote_path), "main")

    assert [log["event"] for log in logs] == ["Cloning robot assets", "Cloned robot assets"]
    assert (logs[0]["repo"], logs[0]["ref"], logs[0]["path"]) == (
        str(remote_path),
        "main",
        str(checkout),
    )
    assert "duration" in logs[1]


@pytest.mark.filterwarnings("error::dimos.robot.assets.git_cache.GitAssetCacheWarning")
def test_cached_commit_needs_no_remote(tmp_path: Path) -> None:
    remote_path, author = _make_remote(tmp_path)
    cache = GitAssetCache(tmp_path / "cache")
    commit = author.head.commit.hexsha
    checkout = cache.resolve(str(remote_path), commit)
    remote_path.rename(tmp_path / "offline.git")

    assert cache.resolve(str(remote_path), commit) == checkout
    assert Repo(checkout).head.commit.hexsha == commit


def test_refresh_preserves_local_only_commits(tmp_path: Path) -> None:
    remote_path, _ = _make_remote(tmp_path)
    cache = GitAssetCache(tmp_path / "cache")
    checkout = cache.resolve(str(remote_path), "main")
    repo = Repo(checkout)
    repo.config_writer().set_value("user", "name", "Local User").set_value(
        "user", "email", "local@example.com"
    ).release()
    (checkout / "local.txt").write_text("keep me")
    repo.index.add(["local.txt"])
    local_commit = repo.index.commit("local-only").hexsha

    with pytest.warns(GitAssetCacheWarning, match="has local-only commits"):
        refreshed = cache.resolve(str(remote_path), "main")

    assert refreshed == checkout
    assert Repo(checkout).head.commit.hexsha == local_commit
    assert (checkout / "local.txt").read_text() == "keep me"


def test_refresh_updates_clean_checkout(tmp_path: Path) -> None:
    remote_path, author = _make_remote(tmp_path)
    cache = GitAssetCache(tmp_path / "cache")
    checkout = cache.resolve(str(remote_path), "main")
    original_commit = Repo(checkout).head.commit.hexsha

    author_path = Path(author.working_tree_dir or "")
    (author_path / "model.urdf").write_text("updated")
    author.index.add(["model.urdf"])
    updated_commit = author.index.commit("update").hexsha
    author.git.push("origin", "main")

    assert cache.resolve(str(remote_path), "main") == checkout
    assert original_commit != updated_commit
    assert Repo(checkout).head.commit.hexsha == updated_commit
    assert (checkout / "model.urdf").read_text() == "updated"


def test_a_shipped_source_is_used_without_git_or_the_cache(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    url, ref = "https://example.com/vendor/arm_description.git", "0123abc"
    shipped = tmp_path / "shipped" / "sources" / GitAssetCache._source_key(url, ref)
    (shipped / "arm_description").mkdir(parents=True)
    (shipped / "arm_description" / "model.urdf").write_text("shipped")
    monkeypatch.setenv("DIMOS_ROBOT_ASSETS_DIR", str(tmp_path / "shipped"))
    monkeypatch.setenv("GIT_ALLOW_PROTOCOL", "")
    cache = GitAssetCache(tmp_path / "cache")

    assert cache.resolve(url, ref) == shipped / "arm_description"
    assert not (tmp_path / "cache").exists()


def test_a_source_that_is_not_shipped_is_cloned_into_the_cache(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    remote_path, _ = _make_remote(tmp_path)
    (tmp_path / "shipped" / "sources").mkdir(parents=True)
    monkeypatch.setenv("DIMOS_ROBOT_ASSETS_DIR", str(tmp_path / "shipped"))
    cache = GitAssetCache(tmp_path / "cache")

    checkout = cache.resolve(str(remote_path), "main")

    assert checkout.is_relative_to(tmp_path / "cache")
    assert (checkout / "model.urdf").read_text() == "initial"
