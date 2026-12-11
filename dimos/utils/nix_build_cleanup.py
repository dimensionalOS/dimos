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

"""After a `nix build` replaces its out link, delete what only the old build used and nothing still alive."""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shlex
import subprocess

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_STILL_IN_USE = re.compile(r"Cannot delete path '([^']+)'")


def nix_build_result(build_command: str, cwd: str | Path | None) -> str | None:
    """The store path a `nix build` command's out link points at now, or None if there is none."""
    if cwd is None:
        return None
    try:
        words = shlex.split(build_command)
    except ValueError:
        return None
    if words[:2] != ["nix", "build"] or "--no-link" in words:
        return None
    out_link = Path(cwd) / "result"
    for flag in ("--out-link", "-o"):
        if flag in words and words.index(flag) + 1 < len(words):
            out_link = Path(cwd) / words[words.index(flag) + 1]
    return os.path.realpath(out_link) if out_link.exists() else None


def _build_graph(out_path: str) -> set[str]:
    """Store paths out_path's build used or made; just its runtime closure if its derivation is gone."""
    paths = set(
        subprocess.check_output(["nix", "path-info", "--recursive", out_path], text=True).split()
    )
    try:
        shown = json.loads(
            subprocess.check_output(
                ["nix", "derivation", "show", "--recursive", out_path],
                text=True,
                stderr=subprocess.DEVNULL,
            )
        )
    except subprocess.CalledProcessError:
        return paths
    derivations = shown.get("derivations", shown)
    # Newer nix names paths without the store directory; join keeps an absolute path as is.
    store_dir = os.path.dirname(out_path)

    for drv_path, drv in derivations.items():
        paths.add(os.path.join(store_dir, drv_path))
        # Newer nix lists sources under inputs.srcs, older nix under inputSrcs.
        sources = drv.get("inputSrcs") or drv.get("inputs", {}).get("srcs", [])
        paths.update(os.path.join(store_dir, src) for src in sources)
        paths.update(
            os.path.join(store_dir, out["path"]) for out in drv["outputs"].values() if "path" in out
        )
    return {path for path in paths if os.path.lexists(path)}


def free_replaced_build(old_path: str | None, new_path: str | None) -> None:
    """Delete what only old_path's build used, skipping anything still alive. Never raises."""
    if old_path is None or new_path is None or old_path == new_path:
        return
    try:
        _free(old_path, new_path)
    except (OSError, KeyError, ValueError, subprocess.CalledProcessError) as error:
        logger.warning("Could not free the old nix build", old=old_path, error=str(error))


def _free(old_path: str, new_path: str) -> None:
    old_only = _build_graph(old_path) - _build_graph(new_path)
    doomed = set(old_only)
    # nix store delete stops at the first live path, so keep it (and its closure) and retry.
    while doomed:
        result = subprocess.run(
            ["nix", "store", "delete", "--stdin"],
            input="\n".join(sorted(doomed)),
            capture_output=True,
            text=True,
        )
        if result.returncode == 0:
            break
        in_use = _STILL_IN_USE.search(result.stderr)
        if in_use is None or in_use.group(1) not in doomed:
            logger.warning("Could not free the old nix build", old=old_path, error=result.stderr)
            return
        kept = set(
            subprocess.check_output(
                ["nix", "path-info", "--recursive", in_use.group(1)], text=True
            ).split()
        )
        doomed = {path for path in doomed if os.path.lexists(path)} - kept
    freed = sum(not os.path.lexists(path) for path in old_only)
    logger.info("Freed the replaced nix build", old=old_path, store_paths_deleted=freed)
