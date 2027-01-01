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


from collections.abc import Iterable
import os
from pathlib import Path
import re
import subprocess
from typing import TYPE_CHECKING

from dimos.utils.data import get_project_root

if TYPE_CHECKING:
    from dimos.robot.assets.model import UsdModel
    from dimos.utils.usd_utils.pxr import Layer, Pxr

# An asset path as usda writes one.
_ASSET_PATH = re.compile(r"@([^@\n]+)@")


def _initialize_git_lfs(repo_root: Path) -> None:
    missing: list[str] = []
    for tool, command in (("git", ["git", "--version"]), ("git-lfs", ["git-lfs", "version"])):
        try:
            subprocess.run(command, capture_output=True, check=True, text=True)
        except (subprocess.CalledProcessError, FileNotFoundError):
            missing.append(tool)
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
        # A pointer is under 200 bytes and starts with the spec line.
        if file_path.stat().st_size > 1024:
            return False
        with open(file_path, encoding="utf-8") as f:
            return f.readline().strip().startswith("version https://git-lfs.github.com/spec/")
    except (UnicodeDecodeError, OSError):
        return False


def pull_usd_assets(layers: Iterable[str], root: Path | None = None) -> None:
    """Fetch, in one pull, the files these usda layers name that are Git LFS pointers: absolute names, and relative ones under `root`."""
    # Read off the text, not walked with pxr: a walk opens every layer the stage references, pointers or not.
    named = {Path(asset) for layer in layers for asset in _ASSET_PATH.findall(layer)}
    under = {root / path for path in named if not path.is_absolute()} if root is not None else set()
    pull_lfs_files({path for path in named if path.is_absolute()} | under)


def pull_model_assets(model: "UsdModel") -> None:
    """Fetch the Git LFS pointers a model's own layer file names, before anything opens a stage of it."""
    source = model.source_path
    if source is not None and source.suffix == ".usda":
        pull_usd_assets([source.read_text()], root=source.parent)


def pull_usd_layers(pxr: "Pxr", root: "Layer") -> None:
    """Fetch the Git LFS pointers ``root`` reaches, a layer at a time, so each nested layer is its content before it is opened."""
    from dimos.utils.usd_utils.assets import URL_PATTERN

    queue, seen = [root], set()
    while queue:
        layer = queue.pop()
        named: list[str] = []
        pxr.UsdUtils.ModifyAssetPaths(layer, lambda name, named=named: named.append(name) or name)
        paths = {
            Path(os.path.normpath(layer.ComputeAbsolutePath(name)))
            for name in named
            if name and not URL_PATTERN.match(name)
        }
        present = [path for path in paths if path.is_file()]
        pull_lfs_files(present)
        for path in present:
            if path not in seen and pxr.Sdf.FileFormat.FindByExtension(path.suffix[1:]):
                seen.add(path)
                queue.append(pxr.Sdf.Layer.FindOrOpen(str(path)))


def pull_lfs_files(paths: Iterable[Path]) -> None:
    """Fetch, in one pull, every file among `paths` that is a Git LFS pointer (a clone the install docs make skips smudging, so it has them)."""
    pointers = sorted({path.resolve() for path in paths if _is_lfs_pointer_file(path)})
    if not pointers:
        return
    repo_root = get_project_root().resolve()
    fetchable = [
        str(path.relative_to(repo_root)) for path in pointers if path.is_relative_to(repo_root)
    ]
    if fetchable:
        _initialize_git_lfs(repo_root)
        # --exclude= overrides a lfs.fetchexclude setting.
        subprocess.run(
            ["git", "lfs", "pull", "--include", ",".join(fetchable), "--exclude="],
            cwd=repo_root,
            check=True,
        )
    left = [str(path) for path in pointers if _is_lfs_pointer_file(path)]
    if left:
        raise RuntimeError(
            f"{len(left)} file(s) are still Git LFS pointers, not their content "
            f"(outside {repo_root}, or not on the LFS server): {left[:5]}"
        )
