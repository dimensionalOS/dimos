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

from datetime import datetime
from functools import cache
from hashlib import sha256 as hash_bytes
from importlib.metadata import version
import os
from pathlib import Path, PurePath
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
from typing import Any

from filelock import FileLock

from dimos.constants import DIMOS_PROJECT_ROOT, STATE_DIR, WRITE_ROOT
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_REPO_URL = "https://github.com/dimensionalOS/dimos.git"


def _get_user_data_dir() -> Path:
    """Get platform-specific user data directory."""
    system = platform.system()
    # if virtual env is available, use it to keep venv's from fighting over data
    # a better fix for large files will be added later to minimize storage duplication
    if os.environ.get("VIRTUAL_ENV"):
        venv_data_dir = Path(
            f"{os.environ.get('VIRTUAL_ENV')}/lib/python{sys.version_info.major}.{sys.version_info.minor}/site-packages/dimos/data"
        )
        return venv_data_dir

    if system == "Linux":
        # Use XDG_DATA_HOME if set, otherwise default to ~/.local/share
        xdg_data_home = os.environ.get("XDG_DATA_HOME")
        if xdg_data_home:
            return Path(xdg_data_home) / "dimos"
        return Path.home() / ".local" / "share" / "dimos"
    elif system == "Darwin":  # macOS
        return Path.home() / "Library" / "Application Support" / "dimos"
    else:
        # Fallback for other systems
        return Path.home() / ".dimos"


def _repo_ref() -> str:
    """The ref an installed package clones: the tag of its release, or main.

    A source tree without .git, such as sources copied into a Docker image, is a build
    of main whatever its version says. A version that has no tag yet is not released.
    """
    # Installing a wheel puts its dist-info next to the package. A source tree has none.
    if not any(DIMOS_PROJECT_ROOT.glob("dimos-*.dist-info")):
        return "main"
    tag = f"v{version('dimos')}"
    found = subprocess.run(
        ["git", "ls-remote", "--exit-code", "--tags", _REPO_URL, f"refs/tags/{tag}"],
        capture_output=True,
        text=True,
    )
    if found.returncode == 2:  # the remote answered and has no such tag
        return "main"
    found.check_returncode()
    return tag


@cache
def get_project_root() -> Path:
    # Check if running from git repo
    if (DIMOS_PROJECT_ROOT / ".git").exists():
        return DIMOS_PROJECT_ROOT

    # Running as installed package - clone repo to data dir
    try:
        data_dir = _get_user_data_dir()
        data_dir.mkdir(parents=True, exist_ok=True)
        # Test if writable
        with tempfile.TemporaryFile(dir=data_dir):
            pass
        logger.info(f"Using local user data directory at '{data_dir}'")
    except (OSError, PermissionError):
        # Fall back to temp dir if data dir not writable
        data_dir = Path(tempfile.gettempdir()) / "dimos"
        data_dir.mkdir(parents=True, exist_ok=True)
        logger.info(f"Using tmp data directory at '{data_dir}'")

    repo_dir = data_dir / "repo"

    with FileLock(data_dir / "repo.lock"):
        # Clone if not already cloned. git writes .git/index last, so a clone that was
        # stopped part-way has none. Remove it, because git only clones into an empty directory.
        if not (repo_dir / ".git" / "index").exists():
            shutil.rmtree(repo_dir, ignore_errors=True)
            logger.info("Cloning the DimOS repository for its data files", path=str(repo_dir))
            started = time.monotonic()
            try:
                env = os.environ.copy()
                env["GIT_LFS_SKIP_SMUDGE"] = "1"
                subprocess.run(
                    [
                        "git",
                        "clone",
                        "--depth",
                        "1",
                        "--branch",
                        _repo_ref(),
                        _REPO_URL,
                        str(repo_dir),
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                    env=env,
                )
            except (FileNotFoundError, subprocess.CalledProcessError) as e:
                reason = (
                    "git is not installed" if isinstance(e, FileNotFoundError) else e.stderr.strip()
                )
                raise RuntimeError(
                    "This needs the DimOS repository, and an installed package has to clone it "
                    f"from https://github.com/dimensionalOS/dimos.git. The clone failed: {reason}\n"
                    "Run from a source checkout, or install git and give this machine access "
                    "to GitHub."
                )
            logger.info(
                "Cloned the DimOS repository", duration=f"{time.monotonic() - started:.1f}s"
            )

    return repo_dir


def _explicit_data_dir() -> Path | None:
    """The directory named by DIMOS_DATA_DIR. It holds unpacked data and is only read."""
    value = os.environ.get("DIMOS_DATA_DIR")
    return Path(value).expanduser().resolve() if value else None


def get_data_dir(extra_path: str | None = None) -> Path:
    data_dir = _explicit_data_dir() or get_project_root() / "data"
    return data_dir / extra_path if extra_path else data_dir


def is_packaged_data(path: str | Path) -> bool:
    root = _explicit_data_dir()
    if root is None:
        return False
    path = Path(path)
    return path.resolve().is_relative_to(root) or path.parent.resolve().is_relative_to(root)


def writable_data_path(path: str | Path) -> Path:
    """Reject an output inside the configured read-only data directory."""
    if is_packaged_data(path):
        raise PermissionError(f"Cannot write {path} inside DIMOS_DATA_DIR")
    return Path(path)


def generated_sibling(path: Path) -> Path:
    """Redirect output normally written next to a packaged input to the state directory."""
    root = _explicit_data_dir()
    if root is None:
        return path
    parent = path.parent.resolve()
    if parent.is_relative_to(root):
        path = writable_data_path(STATE_DIR / parent.relative_to(root) / path.name)
        path.parent.mkdir(parents=True, exist_ok=True)
        return path
    return writable_data_path(path)


def get_generated_data_dir(extra_path: str = "") -> Path:
    """Where to write data that DimOS generates. A directory set by DIMOS_DATA_DIR is only read."""
    if _explicit_data_dir() is not None:
        return writable_data_path(STATE_DIR / extra_path)
    return get_data_dir(extra_path)


def resolve_named_path(name: str | Path, suffix: str = "", must_exist: bool = True) -> Path:
    """A path, a stem in the working directory or WRITE_ROOT, or an LFS name to pull.

    Without ``must_exist`` a name found nowhere is where it would be created: a
    bare name in WRITE_ROOT, a path as given; nothing is pulled.
    """
    s = str(name)
    names = [s] if not suffix or s.endswith(suffix) else [s, s + suffix]
    for candidate in names:
        p = Path(candidate)
        if p.exists():
            return p
        if (WRITE_ROOT / p).exists():
            return WRITE_ROOT / p
    p = Path(names[-1])
    if not must_exist:
        return p if p.is_absolute() or p.parent != Path() else WRITE_ROOT / p
    if p.is_absolute():
        return p
    try:
        return get_data(names[-1])
    except FileNotFoundError:
        if p.name == names[-1]:
            raise
        return get_data(p.name)


def resolve_model_uri(uri: str | Path, *, sha256: str | None = None) -> Path:
    """Resolve a local file or a file URI supported by Hugging Face's filesystem."""
    if sha256 is not None and re.fullmatch(r"[a-fA-F0-9]{64}", sha256) is None:
        raise ValueError("Expected SHA-256 must be 64 hexadecimal characters")

    if isinstance(uri, str) and uri.startswith("hf://"):
        # The Hub client is an optional dependency; local paths do not need it.
        from huggingface_hub import HfFileSystem, hf_hub_download

        try:
            resolved = HfFileSystem().resolve_path(uri)
        except NotImplementedError as exc:
            raise ValueError(f"Expected a Hugging Face file URI with a filename: {uri}") from exc
        if not resolved.path_in_repo:
            raise ValueError(f"Expected a Hugging Face file URI with a filename: {uri}")
        path = Path(
            hf_hub_download(
                repo_id=resolved.repo_id,
                filename=resolved.path_in_repo,
                repo_type=resolved.repo_type,
                revision=resolved.revision,
            )
        )
    elif isinstance(uri, str) and "://" in uri:
        raise ValueError(f"Unsupported model URI: {uri}")
    else:
        path = Path(uri).expanduser()

    if not path.is_file():
        raise FileNotFoundError(path)
    if sha256 is not None:
        digest = hash_bytes()
        with path.open("rb") as model:
            for block in iter(lambda: model.read(1024 * 1024), b""):
                digest.update(block)
        actual = digest.hexdigest()
        if actual != sha256.lower():
            raise ValueError(f"Model digest mismatch for {path}: expected {sha256}, got {actual}")
    return path


def backup_file(path: str | Path, keep_last: int = 3) -> Path | None:
    path = writable_data_path(path)
    if not path.exists():
        return None

    ts = datetime.now().strftime("%Y%m%d%H%M%S")
    backup = path.with_name(f"{path.stem}.{ts}{path.suffix}")
    path.rename(backup)

    pattern = re.compile(rf"^{re.escape(path.stem)}\.\d{{14}}{re.escape(path.suffix)}$")
    backups = sorted(
        p for p in path.parent.glob(f"{path.stem}.*{path.suffix}") if pattern.match(p.name)
    )
    for old in backups[:-keep_last] if keep_last > 0 else backups:
        old.unlink()

    return backup if backup.exists() else None


def _get_lfs_dir() -> Path:
    # The archives belong to the repository, also when DIMOS_DATA_DIR names the data directory.
    return get_project_root() / "data" / ".lfs"


def _initialize_git_lfs(repo_root: Path) -> None:
    missing: list[str] = []

    # Check if git is available
    try:
        subprocess.run(["git", "--version"], capture_output=True, check=True, text=True)
    except (subprocess.CalledProcessError, FileNotFoundError):
        missing.append("git")

    # Check if git-lfs is available
    try:
        subprocess.run(["git-lfs", "version"], capture_output=True, check=True, text=True)
    except (subprocess.CalledProcessError, FileNotFoundError):
        missing.append("git-lfs")

    if missing:
        raise RuntimeError(
            f"Missing required tools: {', '.join(missing)}.\n\n"
            "Git LFS installation instructions: https://git-lfs.github.io/"
        )

    subprocess.run(
        ["git", "lfs", "install", "--local", "--skip-repo"],
        cwd=repo_root,
        capture_output=True,
        check=False,
        text=True,
    )


def _is_lfs_pointer_file(file_path: Path) -> bool:
    try:
        # LFS pointer files are small (typically < 200 bytes) and start with specific text
        if file_path.stat().st_size > 1024:  # LFS pointers are much smaller
            return False

        with open(file_path, encoding="utf-8") as f:
            first_line = f.readline().strip()
            return first_line.startswith("version https://git-lfs.github.com/spec/")

    except (UnicodeDecodeError, OSError):
        return False


def _lfs_pull(file_path: Path, repo_root: Path, *, retries: int = 2) -> None:
    relative_path = file_path.relative_to(repo_root)

    env = os.environ.copy()
    env["GIT_LFS_FORCE_PROGRESS"] = "1"

    last_err: subprocess.CalledProcessError | None = None
    for attempt in range(1, retries + 2):  # retries + 1 total attempts
        try:
            subprocess.run(
                # --exclude= overrides lfs.fetchexclude from .lfsconfig, which
                # otherwise silently skips data/.lfs/* even when --include matches.
                ["git", "lfs", "pull", "--include", str(relative_path), "--exclude="],
                cwd=repo_root,
                check=True,
                env=env,
            )
            return
        except subprocess.CalledProcessError as e:
            last_err = e
            if attempt <= retries:
                time.sleep(attempt)  # 1s, 2s backoff

    raise RuntimeError(
        f"Failed to pull LFS file {file_path} after {retries + 1} attempts: {last_err}"
    )


def _decompress_archive(filename: str | Path) -> Path:
    """Extract ``<name>.tar.gz``, whose single top-level entry is ``<name>``.

    Extracts into a staging directory and renames the entry into place, so a
    concurrent reader sees either nothing or the complete tree.
    """
    target_dir = get_data_dir()
    filename_path = Path(filename)
    name = filename_path.name.replace(".tar.gz", "")
    staging = Path(tempfile.mkdtemp(dir=target_dir, prefix=f".{name}."))
    try:
        with tarfile.open(filename_path, "r:gz") as tar:
            tar.extractall(staging, filter="data")
        (staging / name).rename(target_dir / name)
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    return target_dir / name


def _pull_lfs_archive(filename: str | Path) -> Path:
    repo_root = get_project_root()
    file_path = _get_lfs_dir() / (str(filename) + ".tar.gz")

    # A wheel upgrade can request an archive added after its data checkout was cloned.
    if not file_path.exists() and repo_root != DIMOS_PROJECT_ROOT:
        refresh = subprocess.run(
            ["git", "pull", "--ff-only", "origin", "main"],
            cwd=repo_root,
            env={**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"},
            capture_output=True,
            text=True,
        )
        if refresh.returncode:
            raise FileNotFoundError(
                f"Missing archive {file_path}. Git refresh failed: {refresh.stderr.strip()}"
            )

    if not file_path.exists():
        raise FileNotFoundError(f"Missing data archive: {file_path}")

    # If it's an LFS pointer file, ensure LFS is set up and pull the file
    if _is_lfs_pointer_file(file_path):
        _initialize_git_lfs(repo_root)
        _lfs_pull(file_path, repo_root)

        # Verify the file was actually downloaded
        if _is_lfs_pointer_file(file_path):
            raise RuntimeError(
                f"Failed to download LFS file '{filename}'. The file is still a pointer after attempting to pull."
            )

    return file_path


def get_data(name: str | Path) -> Path:
    """
    Get the path to a test data, downloading from LFS if needed.

    This function will:
    1. Check that Git LFS is available
    2. Locate the file in the tests/data directory
    3. Initialize Git LFS if needed
    4. Download the file from LFS if it's a pointer file
    5. Return the Path object to the actual file or dir

    Supports nested paths like "dataset/subdir/file.jpg" - will download and
    decompress "dataset" archive but return the full nested path.

    When DIMOS_DATA_DIR is set, the path is looked up in that directory and
    nothing else happens: no repository, no Git LFS, no write. A name that is
    not there raises FileNotFoundError.

    Args:
        name: Name of the test file or dir, optionally with nested path
              (e.g., "lidar_sample.bin" or "dataset/frames/001.png")

    Returns:
        Path: Path object to the test file or dir

    Raises:
        RuntimeError: If Git LFS is not available or LFS operations fail
        FileNotFoundError: If the test file doesn't exist

    Usage:
        # Simple file/dir
        file_path = get_data("sample.bin")

        # Nested path - downloads "dataset" archive, returns path to nested file
        frame = get_data("dataset/frames/001.png")
    """
    data_dir = get_data_dir()
    file_path = data_dir / name

    # already pulled and decompressed, return it directly
    if file_path.exists():
        return file_path

    # An explicit data directory is complete as supplied. Nothing is fetched into it.
    if _explicit_data_dir() is not None:
        raise FileNotFoundError(
            f"Data '{name}' not found in {data_dir}, the directory set by DIMOS_DATA_DIR"
        )

    # extract archive root (first path component) and nested path
    path_parts = Path(name).parts
    archive_name = path_parts[0]
    nested_path = Path(*path_parts[1:]) if len(path_parts) > 1 else None

    # A refresh can replace other archives while they are being read. Serialize
    # cache fills in the managed checkout. Source checkouts only need per-archive locks.
    repo_root = get_project_root()
    lock_path = (
        data_dir / f".{archive_name}.lock"
        if repo_root == DIMOS_PROJECT_ROOT
        else repo_root.parent / "repo.lock"
    )
    with FileLock(lock_path):
        if not (data_dir / archive_name).exists():
            _decompress_archive(_pull_lfs_archive(archive_name))
    archive_path = data_dir / archive_name

    # return full path including nested components
    if nested_path:
        return archive_path / nested_path
    return archive_path


class LfsPath(type(Path())):  # type: ignore[misc]
    """
    A Path subclass that lazily downloads LFS data when accessed.

    This is useful for both lazy loading and differentiating between LFS paths and regular paths.

    This class wraps pathlib.Path and ensures that get_data() is called
    before any meaningful filesystem operation, making LFS data lazy-loaded.

    Usage:
        path = LfsPath("sample_data")
        # No download yet

        with path.open('rb') as f:  # Downloads now if needed
            data = f.read()

        # Or use any Path operation:
        if path.exists():  # Downloads now if needed
            files = list(path.iterdir())
    """

    _lfs_filename: str | Path
    _lfs_resolved_cache: Path | None

    def __new__(cls, filename: str | Path) -> "LfsPath":
        # Create instance with a placeholder path to satisfy Path.__new__
        # We use "." as a dummy path that always exists
        instance: LfsPath = super().__new__(cls, ".")
        # Store the actual filename as an instance attribute
        object.__setattr__(instance, "_lfs_filename", filename)
        object.__setattr__(instance, "_lfs_resolved_cache", None)
        return instance

    def _ensure_downloaded(self) -> Path:
        """Ensure the LFS data is downloaded and return the resolved path."""
        cache: Path | None = object.__getattribute__(self, "_lfs_resolved_cache")
        if cache is None:
            filename = object.__getattribute__(self, "_lfs_filename")
            cache = get_data(filename)
            object.__setattr__(self, "_lfs_resolved_cache", cache)
        return cache

    def __getattribute__(self, name: str) -> object:
        # During Path.__new__(), _lfs_filename hasn't been set yet.
        # Fall through to normal Path behavior until construction is complete.
        try:
            object.__getattribute__(self, "_lfs_filename")
        except AttributeError:
            return object.__getattribute__(self, name)

        # Copying and serializer/type introspection must inspect the lazy wrapper,
        # not materialize the asset (including probes for absent attributes). The CBOR
        # codec is not listed: it looks cbor_encode up on the class, never the instance.
        if name in (
            "_lfs_filename",
            "_lfs_resolved_cache",
            "_ensure_downloaded",
            "__class__",
            "__copy__",
            "__deepcopy__",
            "__pydantic_serializer__",
            "__dataclass_fields__",
        ):
            return object.__getattribute__(self, name)

        # For all other attributes, ensure download first then delegate to resolved path
        resolved = object.__getattribute__(self, "_ensure_downloaded")()
        return getattr(resolved, name)

    def cbor_encode(self) -> str:
        return str(object.__getattribute__(self, "_lfs_filename"))

    @classmethod
    def cbor_decode(cls, filename: str) -> "LfsPath":
        return cls(filename)

    def __copy__(self) -> "LfsPath":
        copied = LfsPath(self._lfs_filename)
        object.__setattr__(copied, "_lfs_resolved_cache", self._lfs_resolved_cache)
        return copied

    def __deepcopy__(self, memo: dict[int, Any]) -> "LfsPath":
        copied = self.__copy__()
        memo[id(self)] = copied
        return copied

    def __str__(self) -> str:
        """String representation returns resolved path."""
        return str(self._ensure_downloaded())

    def __fspath__(self) -> str:
        """Return filesystem path, downloading from LFS if needed."""
        return str(self._ensure_downloaded())

    def __hash__(self) -> int:
        """Hash the resolved path instead of pathlib's placeholder state."""
        return hash(self._ensure_downloaded())

    def __eq__(self, other: object) -> bool:
        """Two lazy paths compare by name without downloading; anything else by resolved path.

        pathlib's __eq__ reads attributes that would materialize the asset, and since
        Python 3.13 dataclasses compare fields with == even when they are the same object.
        """
        if isinstance(other, LfsPath):
            return str(object.__getattribute__(self, "_lfs_filename")) == str(
                object.__getattribute__(other, "_lfs_filename")
            )
        if not isinstance(other, PurePath):
            return NotImplemented
        return self._ensure_downloaded() == other

    def __truediv__(self, other: object) -> "LfsPath":
        """Path division operator - returns a new lazy LfsPath (no download)."""
        filename = object.__getattribute__(self, "_lfs_filename")
        return LfsPath(f"{filename}/{other}")

    def __rtruediv__(self, other: object) -> Path:
        """Reverse path division operator."""
        return other / self._ensure_downloaded()  # type: ignore[operator]
