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

"""Git-backed cache for source repositories and other assets."""

from __future__ import annotations

from hashlib import sha256
import os
from pathlib import Path
import shutil
import tempfile
import time
from urllib.parse import urlparse
import warnings

from filelock import FileLock
from git import Git, GitCommandError, InvalidGitRepositoryError, NoSuchPathError, Repo

from dimos.constants import CACHE_DIR
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

DEFAULT_ROBOT_ASSET_CACHE_ROOT = CACHE_DIR / "robot_assets"
_CLONE_TIMEOUT = 300
_FETCH_TIMEOUT = 30


def shipped_robot_assets_dir() -> Path | None:
    """The directory named by DIMOS_ROBOT_ASSETS_DIR. An install ships robot descriptions there."""
    value = os.environ.get("DIMOS_ROBOT_ASSETS_DIR")
    return Path(value).expanduser().resolve() if value else None


class GitAssetCacheError(RuntimeError):
    """Raised when an asset source cannot be resolved."""


class GitAssetCacheWarning(RuntimeWarning):
    """Warning emitted when a cached checkout is usable but not fresh."""


class GitAssetCache:
    """Reuse local pinned commits and refresh other refs without overwriting local work.

    Shipped sources bypass the cache. Failed updates leave the cached checkout available.
    """

    def __init__(self, cache_root: Path | str = DEFAULT_ROBOT_ASSET_CACHE_ROOT) -> None:
        self.cache_root = Path(cache_root).expanduser()
        self._sources_root = self.cache_root / "sources"
        self._locks_root = self.cache_root / "locks"

    def resolve(self, repo_url: str, ref: str) -> Path:
        """Return a local checkout for `repo_url` at `ref`."""
        key = self._source_key(repo_url, ref)
        slug = self._repo_slug(repo_url)
        # A shipped copy is only read: no fetch, no lock file, no git.
        shipped_dir = shipped_robot_assets_dir()
        if shipped_dir is not None and (shipped_dir / "sources" / key / slug).is_dir():
            return shipped_dir / "sources" / key / slug
        checkout_path = self._sources_root / key / slug
        lock_path = self._locks_root / f"{key}.lock"

        self._sources_root.mkdir(parents=True, exist_ok=True)
        self._locks_root.mkdir(parents=True, exist_ok=True)

        with FileLock(str(lock_path)):
            if not checkout_path.exists():
                return self._clone_missing(repo_url, ref, checkout_path)
            return self._refresh_cached(repo_url, ref, checkout_path)

    @staticmethod
    def _source_key(repo_url: str, ref: str) -> str:
        return sha256(f"{repo_url}\0{ref}".encode()).hexdigest()[:16]

    @staticmethod
    def _repo_slug(repo_url: str) -> str:
        parsed_path = urlparse(repo_url).path or repo_url
        slug = Path(parsed_path.rstrip("/")).name
        if slug.endswith(".git"):
            slug = slug[:-4]
        slug = "".join(char if char.isalnum() or char in {"-", "_", "."} else "-" for char in slug)
        return slug or "checkout"

    def _clone_missing(self, repo_url: str, ref: str, checkout_path: Path) -> Path:
        temp_parent = checkout_path.parent
        temp_parent.mkdir(parents=True, exist_ok=True)
        temp_path = Path(tempfile.mkdtemp(prefix=f".{checkout_path.name}-", dir=temp_parent))
        logger.info("Cloning robot assets", repo=repo_url, ref=ref, path=str(checkout_path))
        started = time.monotonic()
        try:
            # GitPython applies the timeout to synchronous commands.
            Git.check_unsafe_protocols(repo_url)
            Git().clone("--", repo_url, str(temp_path), kill_after_timeout=_CLONE_TIMEOUT)
            self._checkout_ref(Repo(temp_path), ref)
            temp_path.rename(checkout_path)
        except Exception as exc:
            shutil.rmtree(temp_path, ignore_errors=True)
            raise GitAssetCacheError(
                f"Failed to fetch Git asset source {repo_url!r} at ref {ref!r}: {exc}"
            ) from exc
        logger.info(
            "Cloned robot assets", repo=repo_url, duration=f"{time.monotonic() - started:.1f}s"
        )
        return checkout_path

    def _refresh_cached(self, repo_url: str, ref: str, checkout_path: Path) -> Path:
        try:
            repo = Repo(checkout_path)
        except (InvalidGitRepositoryError, NoSuchPathError) as exc:
            raise GitAssetCacheError(
                f"Cached asset path {checkout_path} is not a valid Git repository"
            ) from exc

        if repo.is_dirty(untracked_files=True):
            warnings.warn(
                f"Git asset cache {checkout_path} has local changes; skipping upstream update.",
                GitAssetCacheWarning,
                stacklevel=2,
            )
            return checkout_path

        try:
            if Repo.re_hexsha_only.fullmatch(ref) and repo.is_valid_object(ref, "commit"):
                if repo.head.commit.hexsha == ref.lower():
                    return checkout_path
            else:
                repo.git.fetch("--tags", "--", "origin", kill_after_timeout=_FETCH_TIMEOUT)
            protection_reason = _git_protection_reason(repo)
            if protection_reason is not None:
                warnings.warn(
                    f"Git asset cache {checkout_path} {protection_reason}; "
                    "skipping upstream update.",
                    GitAssetCacheWarning,
                    stacklevel=2,
                )
                return checkout_path
            self._checkout_ref(repo, ref)
            return checkout_path
        except Exception as exc:
            warnings.warn(
                f"Could not update Git asset cache {checkout_path}; using cached checkout: {exc}",
                GitAssetCacheWarning,
                stacklevel=2,
            )
            return checkout_path

    @staticmethod
    def _checkout_ref(repo: Repo, ref: str) -> None:
        """Check out a branch, tag, or commit and update clean worktrees safely."""
        remote_ref = f"origin/{ref}"
        remote_refs = {str(r) for r in repo.remotes.origin.refs}

        if remote_ref in remote_refs:
            repo.git.checkout("-B", ref, remote_ref)
            repo.git.reset("--hard", remote_ref)
            return

        try:
            repo.git.checkout(ref)
        except GitCommandError as exc:
            raise GitAssetCacheError(f"Could not check out ref {ref!r}") from exc


def git_checkout_protection_reason(checkout: Path) -> str | None:
    """Return why a cached checkout must be preserved, if any."""
    try:
        return _git_protection_reason(Repo(checkout))
    except (GitCommandError, InvalidGitRepositoryError, NoSuchPathError, OSError) as error:
        return f"could not inspect Git checkout: {error}"


def _git_protection_reason(repo: Repo) -> str | None:
    if repo.is_dirty(untracked_files=True):
        return "has local changes"
    local_commits = repo.git.rev_list("HEAD", "--not", "--remotes", "--tags")
    if local_commits.strip():
        return "has local-only commits"
    return None
