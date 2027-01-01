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

"""Transport-agnostic domain ID generation, sanitization, and backend mapping.

This module intentionally uses only the Python standard library so
``GlobalConfig`` and the CLI stay free of heavy imports at startup.
"""

from __future__ import annotations

import ctypes
from functools import lru_cache
import hashlib
from pathlib import Path
import re
import socket
import sys
import uuid

# Every domain ID is a single Zenoh key expression segment (no slashes or wildcards).
DOMAIN_ID_PATTERN = r"^[A-Za-z0-9_.-]*$"
DOMAIN_ENV_ALIASES = ("DIMOS_DOMAIN_ID", "domain_id", "ZENOH_DOMAIN", "zenoh_domain")
_DOMAIN_ENV_NAMES = frozenset(alias.lower() for alias in DOMAIN_ENV_ALIASES)
_DOMAIN_ID_RE = re.compile(DOMAIN_ID_PATTERN)
_DISALLOWED_SEGMENT_RE = re.compile(r"[^A-Za-z0-9_.-]+")
_UNSIGNED_INT_RE = re.compile(r"0|[1-9][0-9]*")

# LCM multicast port allocation:
# - Unscoped domain (""):          stock LCM port 7667
# - pytest conftest isolation:     7700..12699 (5000 buckets)
# - Domain-scoped LCM runs:        12700..17699 (5000 buckets)
DEFAULT_LCM_HOST = "239.255.76.67"
DEFAULT_LCM_PORT = 7667
LCM_DOMAIN_PORT_BASE = 12700
LCM_DOMAIN_PORT_BUCKETS = 5000

# Standard ROS 2 / CycloneDDS integer domain range: 0..101.
DDS_MAX_DOMAIN_ID = 101

_LINUX_MACHINE_ID_PATHS = (
    Path("/etc/machine-id"),
    Path("/var/lib/dbus/machine-id"),
)
_CONTAINER_MARKER_PATHS = (
    Path("/.dockerenv"),
    Path("/run/.containerenv"),
)


def domain_env_alias(name: str) -> str | None:
    """Return the ungrouped domain alias used by the blueprint parser."""
    group, separator, field = name.partition("__")
    if separator and group.lower() == "g":
        name = field.replace("-", "_")
    return name if name.lower() in _DOMAIN_ENV_NAMES else None


def validate_domain_id(domain_id: str) -> str:
    """Validate that *domain_id* is a single safe key-expression segment (or empty)."""
    if not isinstance(domain_id, str) or not _DOMAIN_ID_RE.fullmatch(domain_id):
        raise ValueError(f"Invalid domain id {domain_id!r}: must match {DOMAIN_ID_PATTERN}")
    return domain_id


def sanitize_domain_segment(name: str, *, max_len: int = 32) -> str:
    """Turn an arbitrary directory name into a clean single key-expression segment."""
    cleaned = _DISALLOWED_SEGMENT_RE.sub("-", name).strip(".-_")
    if len(cleaned) > max_len:
        cleaned = cleaned[:max_len].rstrip(".-_")
    return cleaned or "dir"


def _in_container() -> bool:
    return any(path.exists() for path in _CONTAINER_MARKER_PATHS)


def _read_linux_machine_id() -> str | None:
    for path in _LINUX_MACHINE_ID_PATHS:
        try:
            value = path.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if value and set(value) != {"0"}:
            return value
    return None


def _read_macos_machine_id() -> str | None:
    try:
        libc = ctypes.CDLL("libSystem.B.dylib")
        buf = ctypes.create_string_buffer(16)
        timespec = (ctypes.c_long * 2)(0, 0)
        if libc.gethostuuid(buf, ctypes.byref(timespec)) == 0:
            return str(uuid.UUID(bytes=buf.raw))
    except Exception:
        return None
    return None


@lru_cache(maxsize=1)
def _compute_machine_id() -> str:
    linux_id = _read_linux_machine_id()
    if linux_id is not None:
        # Containers built from the same image may share a baked /etc/machine-id;
        # mixing the container hostname keeps sibling containers isolated.
        if _in_container():
            return f"{linux_id}:{socket.gethostname()}"
        return linux_id

    if sys.platform == "darwin":
        macos_id = _read_macos_machine_id()
        if macos_id is not None:
            return macos_id

    hostname = socket.gethostname()
    node = uuid.getnode()
    # Bit 40 (multicast bit) is set when uuid.getnode() fell back to a random
    # address, which would differ across processes on the same host.
    if (node & (1 << 40)) == 0:
        return f"{hostname}:{node:012x}"
    return hostname or "unknown"


def get_machine_id() -> str:
    """Return a deterministic identifier for the current machine or container."""
    return _compute_machine_id()


def resolve_workspace_dir(directory: Path | str | None = None) -> Path:
    """Resolve the workspace directory used to derive the default domain ID.

    When *directory* is omitted, starts from ``Path.cwd()``. If the directory
    lies inside a Git checkout or worktree (`.git` directory or worktree file),
    returns that checkout/worktree root so tools invoked from subdirectories
    share the same domain while sibling worktrees remain isolated. Stops before
    the user's home directory (unless cwd is home itself) so a dotfiles repo in
    ``~/.git`` does not collapse unrelated directories under ``~``.
    """
    if directory is None:
        try:
            current = Path.cwd().resolve()
        except OSError:
            return Path.home().resolve()
    else:
        current = Path(directory).expanduser().resolve()

    home: Path | None
    try:
        home = Path.home().resolve()
    except RuntimeError:
        home = None

    for candidate in (current, *current.parents):
        if home is not None and candidate == home and current != home:
            break
        if (candidate / ".git").exists():
            return candidate
    return current


def workspace_dotenv_paths(
    directory: Path | str | None = None,
    *,
    filename: str = ".env",
) -> tuple[Path, ...]:
    """Return ``.env`` path(s) for *directory* in low-to-high precedence order.

    When *directory* is a subdirectory of a Git checkout or worktree, returns
    ``(workspace_root / filename, directory / filename)`` so a root ``.env``
    applies consistently from subdirectories too.
    """
    if directory is None:
        try:
            current = Path.cwd().resolve()
        except OSError:
            return ()
    else:
        current = Path(directory).expanduser().resolve()
    workspace = resolve_workspace_dir(current)
    if workspace != current:
        return (workspace / filename, current / filename)
    return (current / filename,)


def default_domain_id(
    directory: Path | str | None = None,
    *,
    machine_id: str | None = None,
) -> str:
    """Deterministically compute a default domain ID from ``(machine_id, directory)``.

    Format: ``<sanitized-dir-name>-<8-hex-blake2b>``, always a single valid
    Zenoh key-expression segment matching :data:`DOMAIN_ID_PATTERN`.
    """
    workspace = resolve_workspace_dir(directory)
    resolved_machine = get_machine_id() if machine_id is None else machine_id
    slug = sanitize_domain_segment(workspace.name)
    digest = hashlib.blake2b(
        f"{resolved_machine}\0{workspace.as_posix()}".encode(),
        digest_size=4,
    ).hexdigest()
    return f"{slug}-{digest}"


def zenoh_prefix_for_domain(domain_id: str) -> str:
    """Return ``dimos/`` for an empty domain or ``dimos-domains/<domain_id>/``."""
    validate_domain_id(domain_id)
    return f"dimos-domains/{domain_id}/" if domain_id else "dimos/"


def lcm_port_for_domain(domain_id: str) -> int:
    """Deterministically map *domain_id* to an LCM UDP multicast port.

    Empty domain maps to the stock LCM port (7667). Non-empty domains hash into
    ``[12700, 17700)``, disjoint from stock 7667 and pytest's 7700..12699 range.
    """
    validate_domain_id(domain_id)
    if not domain_id:
        return DEFAULT_LCM_PORT
    bucket = (
        int.from_bytes(hashlib.blake2b(domain_id.encode(), digest_size=2).digest(), "big")
        % LCM_DOMAIN_PORT_BUCKETS
    )
    return LCM_DOMAIN_PORT_BASE + bucket


def lcm_url_for_domain(
    domain_id: str,
    *,
    host: str = DEFAULT_LCM_HOST,
    ttl: int = 0,
) -> str:
    """Return the LCM multicast URL corresponding to *domain_id*."""
    return f"udpm://{host}:{lcm_port_for_domain(domain_id)}?ttl={ttl}"


def dds_domain_id(domain_id: str) -> int:
    """Deterministically map *domain_id* to a CycloneDDS integer domain (0..101).

    - ``""`` maps to ``0`` (unscoped default).
    - Canonical integer strings ``"0"``..``"101"`` map directly to that integer,
      matching ROS 2 ``ROS_DOMAIN_ID`` conventions.
    - Any other string hashes deterministically into ``1..101`` so scoped string
      domains never collide with the unscoped default domain ``0``.
    """
    validate_domain_id(domain_id)
    if not domain_id:
        return 0
    if _UNSIGNED_INT_RE.fullmatch(domain_id):
        parsed = int(domain_id)
        if parsed <= DDS_MAX_DOMAIN_ID:
            return parsed
    digest = hashlib.blake2b(domain_id.encode(), digest_size=2).digest()
    return 1 + (int.from_bytes(digest, "big") % DDS_MAX_DOMAIN_ID)
