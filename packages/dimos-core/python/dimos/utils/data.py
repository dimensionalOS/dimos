# Copyright 2025-2027 Dimensional Inc.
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
import requests

from dimos.constants import CACHE_DIR, DIMOS_PROJECT_ROOT, IS_CHECKOUT, STATE_DIR, WRITE_ROOT
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_REPO_URL = "https://github.com/dimensionalOS/dimos.git"
# Looking up a release tag normally takes a second. A stalled network must not hang a start.
_LS_REMOTE_TIMEOUT_SECONDS = 30

# The public bucket that bin/data-push uploads to. DIMOS_DATA_URL replaces it.
DATA_URL = "https://dimos-data.s3.us-east-2.amazonaws.com"
# A reference is the first 32 hex digits of an archive's SHA-256 and a path inside the archive.
REFERENCE_PATTERN = re.compile(r"(?<![0-9a-f])[0-9a-f]{32}/[\w.-]+")
_REFERENCE_HASH = re.compile(r"[0-9a-f]{32}")
_DOWNLOAD_ATTEMPTS = 4
_DOWNLOAD_TIMEOUT_SECONDS = 60
_PROGRESS_INTERVAL_SECONDS = 10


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


def _installed_version() -> str | None:
    """The version of an installed wheel, or None for a source tree.

    A source tree without .git, such as sources copied into a Docker image, is a build
    of main whatever its version says.
    """
    # Installing a wheel puts its dist-info next to the package. A source tree has none.
    if not any(DIMOS_PROJECT_ROOT.glob("dimos_core-*.dist-info")):
        return None
    return version("dimos-core")


def _is_clone(repo_dir: Path) -> bool:
    """Whether a clone finished. git writes .git/index last."""
    return (repo_dir / ".git" / "index").exists()


def _tag_exists(tag: str) -> bool:
    found = subprocess.run(
        ["git", "ls-remote", "--exit-code", "--tags", _REPO_URL, f"refs/tags/{tag}"],
        capture_output=True,
        text=True,
        timeout=_LS_REMOTE_TIMEOUT_SECONDS,
    )
    if found.returncode == 2:  # the remote answered and has no such tag
        return False
    found.check_returncode()
    return True


def _clone(ref: str, repo_dir: Path) -> Path:
    """Clone ``ref`` into ``repo_dir`` unless it holds a clone. Concurrent callers clone once."""
    with FileLock(repo_dir.with_name(f"{repo_dir.name}.lock")):
        if _is_clone(repo_dir):
            return repo_dir
        # A clone that was stopped part-way has no index. Remove it, because git only
        # clones into an empty directory.
        shutil.rmtree(repo_dir, ignore_errors=True)
        logger.info("Cloning the DimOS repository", ref=ref, path=str(repo_dir))
        started = time.monotonic()
        subprocess.run(
            ["git", "clone", "--depth", "1", "--branch", ref, _REPO_URL, str(repo_dir)],
            check=True,
            capture_output=True,
            text=True,
            env={**os.environ, "GIT_LFS_SKIP_SMUDGE": "1"},
        )
        logger.info("Cloned the DimOS repository", duration=f"{time.monotonic() - started:.1f}s")
    return repo_dir


def _git_failure(error: OSError | subprocess.SubprocessError) -> str:
    if isinstance(error, FileNotFoundError):
        return "git is not installed"
    if isinstance(error, subprocess.CalledProcessError):
        return str(error.stderr).strip()
    return str(error)


def _clone_of_installed_version(data_dir: Path) -> Path:
    """The clone of the installed release's tag, or else the one shared clone of main.

    Main is for a source tree and for a version without a tag, such as a development
    build or a release whose tag is not pushed yet. Such a version looks for its tag on
    every start, and clones it once it exists.
    """
    main_dir = data_dir / "repo-main"
    installed = _installed_version()
    if installed is None:
        return _clone("main", main_dir)
    release_dir = data_dir / f"repo-{installed}"
    if _is_clone(release_dir):
        return release_dir
    tag = f"v{installed}"
    try:
        tagged = _tag_exists(tag)
    except (FileNotFoundError, subprocess.SubprocessError) as error:
        if not _is_clone(main_dir):
            raise
        logger.warning(
            "Cannot look up the release tag, so the clone of main is used and may not match",
            tag=tag,
            error=_git_failure(error),
        )
        return main_dir
    if tagged:
        return _clone(tag, release_dir)
    logger.warning(
        "This version has no release tag, so the clone of main is used and may not match",
        tag=tag,
    )
    return _clone("main", main_dir)


def has_project_root() -> bool:
    """Whether get_project_root() finds the repository without cloning it first.

    The clone of another release does not count, because the installed one clones its own
    tag. The clone of main does: a version without a tag runs from it.
    """
    if IS_CHECKOUT:
        return True
    names = {f"repo-{_installed_version() or 'main'}", "repo-main"}
    return any(_is_clone(_get_user_data_dir() / name) for name in names)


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

    # One clone per release, so an upgrade never builds in the tree of an older version.
    # Releases up to 0.0.16.post1 cloned into "repo". Only its data/ folder is still read.
    try:
        return _clone_of_installed_version(data_dir)
    except (FileNotFoundError, subprocess.SubprocessError) as error:
        raise RuntimeError(
            "This needs the DimOS repository, and an installed package has to clone it "
            f"from {_REPO_URL}. The clone failed: {_git_failure(error)}\n"
            "Run from a source checkout, or install git and give this machine access "
            "to GitHub."
        )


def _explicit_data_dir() -> Path | None:
    """The directory named by DIMOS_DATA_DIR. It holds unpacked data and is only read."""
    value = os.environ.get("DIMOS_DATA_DIR")
    return Path(value).expanduser().resolve() if value else None


def get_data_dir(extra_path: str | None = None) -> Path:
    """Locate local and generated data, preserving an existing installation's data directory."""
    data_dir = _explicit_data_dir()
    if data_dir is None:
        if IS_CHECKOUT:
            data_dir = DIMOS_PROJECT_ROOT / "data"
        else:
            # Keep recordings created by older wheel installations in their original location.
            legacy = _get_user_data_dir() / "repo" / "data"
            data_dir = legacy if legacy.is_dir() else STATE_DIR
    return data_dir / extra_path if extra_path else data_dir


def _data_store() -> Path:
    """Where downloaded datasets are unpacked, one read-only directory per hash."""
    value = os.environ.get("DIMOS_DATA_CACHE")
    return (Path(value).expanduser() if value else CACHE_DIR / "data").resolve()


def published_data_dir() -> Path:
    """The directory a reference is a path in: DIMOS_DATA_DIR, or the store of downloaded datasets."""
    return _explicit_data_dir() or _data_store()


def is_reference(name: str | Path) -> bool:
    """Whether a name starts with the hash of a published archive, as in ``<hash>/<path>``."""
    parts = Path(name).parts
    return bool(parts) and _REFERENCE_HASH.fullmatch(parts[0]) is not None


def _read_only_roots() -> list[Path]:
    """The directory set by DIMOS_DATA_DIR, if any, and the store of downloaded datasets."""
    explicit = _explicit_data_dir()
    return [*([explicit] if explicit else []), _data_store()]


def is_packaged_data(path: str | Path) -> bool:
    path = Path(path)
    return any(
        Path(os.path.abspath(path)).is_relative_to(root)
        or path.resolve().is_relative_to(root)
        or path.parent.resolve().is_relative_to(root)
        for root in _read_only_roots()
    )


def writable_data_path(path: str | Path) -> Path:
    """Reject an output inside DIMOS_DATA_DIR or the store of downloaded datasets."""
    if is_packaged_data(path):
        raise PermissionError(
            f"Cannot write {path}. DIMOS_DATA_DIR and downloaded datasets are read-only"
        )
    return Path(path)


def generated_sibling(path: Path) -> Path:
    """Redirect output normally written next to a packaged input to the state directory."""
    for root in _read_only_roots():
        # A packaged hash directory may itself be a link into a Nix store.
        for parent in (path.parent.resolve(), Path(os.path.abspath(path.parent))):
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
    """A path, a stem in the working directory or WRITE_ROOT, or a name for ``get_data``.

    Without ``must_exist`` a name found nowhere is where it would be created: a
    bare name in WRITE_ROOT, a path as given; nothing is downloaded.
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
        # A reference names one archive. Other data with the same base name is not that data.
        if p.name == names[-1] or is_reference(p):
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


def _remove_write_permission(tree: Path) -> None:
    for directory, _, filenames in os.walk(tree):
        for path in (Path(directory), *(Path(directory, filename) for filename in filenames)):
            if not path.is_symlink():
                path.chmod(path.stat().st_mode & ~0o222)


def _remove_tree(tree: Path) -> None:
    """Delete a tree, also one whose directories have lost their write permission."""
    for directory, _, _ in os.walk(tree):
        os.chmod(directory, 0o755)
    shutil.rmtree(tree, ignore_errors=True)


def _download(url: str, archive: Path) -> str:
    """Stream ``url`` into ``archive`` and return the SHA-256 of what was written.

    A connection that drops is resumed with a Range request.
    """
    limit = os.environ.get("DIMOS_DATA_MAX_DOWNLOAD_BYTES")
    digest = hash_bytes()
    done = 0
    reported = time.monotonic()
    with archive.open("wb") as out:
        for attempt in range(1, _DOWNLOAD_ATTEMPTS + 1):
            try:
                with requests.get(
                    url,
                    headers={"Range": f"bytes={done}-"} if done else {},
                    stream=True,
                    timeout=_DOWNLOAD_TIMEOUT_SECONDS,
                ) as response:
                    # The public cannot list the bucket, so it answers 403 for a missing key.
                    if response.status_code in (403, 404):
                        raise FileNotFoundError(
                            f"{url} is not in the bucket. The hash is wrong, or the archive "
                            "was never published with bin/data-push."
                        )
                    response.raise_for_status()
                    if response.status_code == 206:
                        content_range = response.headers.get("Content-Range", "")
                        match = re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)", content_range)
                        if not match or int(match[1]) != done:
                            raise requests.ConnectionError(
                                f"Unexpected Content-Range: {content_range}"
                            )
                        total = int(match[3])
                    else:
                        # Some mirrors answer a Range request with the entire archive.
                        if done:
                            out.seek(0)
                            out.truncate()
                            digest = hash_bytes()
                            done = 0
                        total = int(response.headers["Content-Length"])
                    if limit and total > int(limit):
                        raise RuntimeError(
                            f"{url} has {total} bytes, and DIMOS_DATA_MAX_DOWNLOAD_BYTES allows "
                            f"{limit}. If a test needs this data, mark it self_hosted so that "
                            "it only runs on the self-hosted runner."
                        )
                    if not done:
                        logger.info("Downloading data", url=url, size=f"{total / 1e6:.1f} MB")
                    for block in response.iter_content(1024 * 1024):
                        out.write(block)
                        digest.update(block)
                        done += len(block)
                        if time.monotonic() - reported > _PROGRESS_INTERVAL_SECONDS:
                            reported = time.monotonic()
                            logger.info("Downloading data", url=url, done=f"{done / total:.0%}")
                    if done < total:
                        raise requests.ConnectionError(f"{url} ended at {done} of {total} bytes")
                break
            except requests.RequestException as error:
                if attempt == _DOWNLOAD_ATTEMPTS:
                    raise
                logger.warning("Data download interrupted, resuming", url=url, error=str(error))
                time.sleep(attempt)
    return digest.hexdigest()


def _fetch_archive(reference_hash: str, store: Path) -> None:
    """Download ``<hash>.tar.gz`` and unpack it as the read-only ``<store>/<hash>``.

    It is unpacked into a staging directory that is renamed into place, so a
    concurrent reader sees either nothing or the complete tree. The caller holds
    the lock of the hash, so the two working paths belong to this call.
    """
    url = f"{os.environ.get('DIMOS_DATA_URL', DATA_URL).rstrip('/')}/{reference_hash}.tar.gz"
    archive = store / f".{reference_hash}.tar.gz"
    staging = store / f".{reference_hash}.unpacking"
    try:
        sha256 = _download(url, archive)
        if not sha256.startswith(reference_hash):
            raise RuntimeError(f"{url} has the SHA-256 {sha256}, which is not its name")
        _remove_tree(staging)  # a process that was killed while it unpacked left one behind
        staging.mkdir()
        with tarfile.open(archive, "r:gz") as tar:
            tar.extractall(staging, filter="data")
        _remove_write_permission(staging)
        # macOS renames only a writable directory, so the top is writable until it is in place.
        if sys.platform == "darwin":
            staging.chmod(staging.stat().st_mode | 0o200)
        published = staging.rename(store / reference_hash)
        if sys.platform == "darwin":
            published.chmod(published.stat().st_mode & ~0o222)
    finally:
        archive.unlink(missing_ok=True)
        _remove_tree(staging)


def _stopped_install(unpacked: Path) -> bool:
    """Whether ``unpacked`` is our macOS install stopped between its rename and its chmod; others' entries are used as they are."""
    if sys.platform != "darwin" or unpacked.is_symlink() or not unpacked.is_dir():
        return False
    status = unpacked.stat()
    return status.st_uid == os.getuid() and bool(status.st_mode & 0o222)


def _get_stored_data(reference: Path, explicit: Path | None) -> Path:
    """Resolve ``<hash>/<path in the archive>`` in the store, downloading the archive once."""
    reference_hash = reference.parts[0]
    store = explicit or _data_store()
    unpacked = store / reference_hash
    if ".." in reference.parts:
        raise ValueError(f"Reference leaves its archive: {reference}")
    if explicit is None and (not unpacked.is_dir() or _stopped_install(unpacked)):
        store.mkdir(parents=True, exist_ok=True)
        with FileLock(store / f".{reference_hash}.lock"):
            if not unpacked.is_dir():  # another process may have fetched it meanwhile
                _fetch_archive(reference_hash, store)
            # Checked again under the lock, as the entry may have changed while waiting for it.
            elif _stopped_install(unpacked):
                unpacked.chmod(unpacked.stat().st_mode & ~0o222)
    path = store / reference
    if not path.resolve().is_relative_to(unpacked.resolve()):
        raise ValueError(f"Reference leaves its archive: {reference}")
    if not path.exists():
        if explicit is not None:
            raise FileNotFoundError(
                f"Data '{reference}' not found in {explicit}, the directory set by DIMOS_DATA_DIR"
            )
        holds = ", ".join(sorted(entry.name for entry in unpacked.iterdir()))
        raise FileNotFoundError(f"'{reference}' is not in its archive, which holds: {holds}")
    return path


def get_data(name: str | Path) -> Path:
    """Get the path to a data file or directory, downloading it on first use.

    A reference is ``<hash>/<path>``: the first 32 hex digits of the SHA-256 of a
    published ``.tar.gz``, then a path inside that archive. The archive is
    downloaded from the data bucket, checked against the hash and unpacked once
    per machine into a read-only store (``~/.cache/dimos/data``, moved by
    DIMOS_DATA_CACHE). ``bin/data-push`` publishes a dataset and prints its reference.

    Any other name is a path in the directory of local and generated data: ``data/``
    of a checkout, or the installed package's local data directory.

    When DIMOS_DATA_DIR is set, the path is looked up in that directory and
    nothing else happens: no download and no write.

    Args:
        name: A reference such as "dd0c1e5aa5e8ec856cb471c5ed256c2d/cafe-smol.jpg",
            or a path of local data.

    Raises:
        FileNotFoundError: The data, or the path inside its archive, does not exist.
        RuntimeError: A download has the wrong SHA-256 or is larger than
            DIMOS_DATA_MAX_DOWNLOAD_BYTES allows.
    """
    explicit = _explicit_data_dir()
    if is_reference(name):
        return _get_stored_data(Path(name), explicit)

    data_dir = get_data_dir()
    file_path = data_dir / name
    if file_path.exists():
        return file_path
    if explicit is not None:
        raise FileNotFoundError(
            f"Data '{name}' not found in {data_dir}, the directory set by DIMOS_DATA_DIR"
        )
    raise FileNotFoundError(
        f"Data '{name}' not found in {data_dir}. A published dataset is named by its "
        "reference, '<hash>/<name>'. See docs/development/large_file_management.md."
    )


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
