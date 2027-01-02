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

"""Resolve xacro $(find pkg) to custom package paths.

xacro's $(find pkg) calls ament_index_python which requires a ROS workspace.
Since DimOS downloads robot descriptions via LFS to custom paths, we need
to redirect package resolution.

When ament_index_python is available (ROS environment), we set up a fake
ament index with symlinks so resolution works natively. Otherwise, we
temporarily patch xacro's _find handler as a fallback.
"""

from __future__ import annotations

from collections.abc import Iterator
import contextlib
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading

from dimos.robot.assets.git_cache import DEFAULT_ROBOT_ASSET_CACHE_ROOT

_lock = threading.Lock()

# Ament index state
_prefix_dir: Path | None = None
_ament_registered: dict[str, Path] = {}

_has_ament: bool
try:
    from ament_index_python.packages import (  # type: ignore[import-not-found,import-untyped]
        get_package_share_directory as _ament_get,  # noqa: F401
    )

    _has_ament = True
except ImportError:
    _has_ament = False


def _setup_ament_index(package_paths: dict[str, Path]) -> None:
    """Create fake ament index entries so get_package_share_directory() works."""
    global _prefix_dir

    if _prefix_dir is None:
        _prefix_dir = DEFAULT_ROBOT_ASSET_CACHE_ROOT / "derived" / "ament_prefix"

    prefix = _prefix_dir
    resource_dir = prefix / "share" / "ament_index" / "resource_index" / "packages"
    resource_dir.mkdir(parents=True, exist_ok=True)

    for pkg_name, pkg_path in package_paths.items():
        resolved = Path(os.fspath(pkg_path)).resolve()
        if _ament_registered.get(pkg_name) == resolved:
            continue

        # Other processes may already be expanding a xacro through this link.
        # Publish the replacement atomically before advertising the package to ament.
        share_link = prefix / "share" / pkg_name
        with TemporaryDirectory(dir=share_link.parent) as staging:
            link = Path(staging) / pkg_name
            link.symlink_to(resolved)
            link.replace(share_link)
        (resource_dir / pkg_name).touch()

        _ament_registered[pkg_name] = resolved

    # Prepend to AMENT_PREFIX_PATH
    prefix_str = str(prefix)
    current = os.environ.get("AMENT_PREFIX_PATH", "")
    if prefix_str not in current.split(os.pathsep):
        os.environ["AMENT_PREFIX_PATH"] = (
            f"{prefix_str}{os.pathsep}{current}" if current else prefix_str
        )


@contextlib.contextmanager
def _patch_xacro_find(package_paths: dict[str, Path]) -> Iterator[None]:
    """Fallback: temporarily patch xacro's _find when ament is unavailable."""
    from xacro import substitution_args  # type: ignore[import-untyped]

    original_find = substitution_args._find

    def custom_find(resolved: str, a: str, args: list[str], context: dict[str, str]) -> str:
        pkg_name = args[0] if args else ""
        if pkg_name in package_paths:
            pkg_path = str(Path(os.fspath(package_paths[pkg_name])).resolve())
            return resolved.replace(f"$({a})", pkg_path)
        return str(original_find(resolved, a, args, context))

    substitution_args._find = custom_find
    try:
        yield
    finally:
        substitution_args._find = original_find


def ensure_ament_packages(package_paths: dict[str, Path]) -> None:
    """Register packages so xacro $(find pkg) resolves to our paths.

    Uses ament_index_python when available, otherwise stores paths for
    the monkey-patch fallback used in :func:`expand_xacro`.
    """
    if not package_paths or not _has_ament:
        return

    with _lock:
        _setup_ament_index(package_paths)


def expand_xacro(path: Path, package_paths: dict[str, Path], xacro_args: dict[str, str]) -> str:
    """Expand a Xacro file to URDF XML, resolving $(find pkg) from package paths.

    Uses ament_index_python when available, falls back to patching xacro otherwise.
    """
    try:
        import xacro
    except ImportError:
        msg = (
            "xacro is required for processing .xacro files. "
            "Install the xacro extra: pip install 'dimos-core[xacro]'"
        )
        raise ImportError(msg)
    import xacro

    if _has_ament:
        ensure_ament_packages(package_paths)
        doc = xacro.process_file(str(path), mappings=xacro_args)
    else:
        # xacro's substitution handler is process-global, so serialize the
        # temporary fallback patch.
        with _lock, _patch_xacro_find(package_paths):
            doc = xacro.process_file(str(path), mappings=xacro_args)

    return str(doc.toprettyxml(indent="  "))
