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

"""Where the first-party Python code and the docs pages are.

Every check that walks the tree asks here. A check with its own idea of the folders
keeps passing after code moves, because it no longer sees the moved files.
"""

from pathlib import Path
import subprocess
import sys
from typing import Any

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from dimos.constants import DIMOS_PROJECT_ROOT

OLD_PLACES = ("dimos", "experimental/gateway")


def read_toml(path: Path) -> dict[str, Any]:
    return tomllib.loads(path.read_text())


def source_dirs() -> dict[Path, str]:
    """Every folder that holds first-party code, with the package its files are imported as.

    The scripts that cannot import this repeat the dimos folders: bin/native-modules,
    bin/pyo3-extensions, bin/fetch-test-data, packaging/appimage/check_data.py and
    web/topic-runtime/export_source.py.
    """
    return {
        **dict.fromkeys(dimos_dirs(), "dimos"),
        DIMOS_PROJECT_ROOT / "packages/app/python/experimental/gateway": "experimental.gateway",
    }


def docs_dirs() -> list[Path]:
    """The folders that hold the pages of the docs site: `docs/` and the one of each package."""
    return [DIMOS_PROJECT_ROOT / "docs", *sorted(DIMOS_PROJECT_ROOT.glob("packages/*/docs"))]


def dimos_dirs() -> list[Path]:
    """The folders whose files are imported as `dimos.*`."""
    return sorted(DIMOS_PROJECT_ROOT.glob("packages/*/python/dimos"))


def old_place_files() -> list[Path]:
    """What git does not ignore in the root folders that held the code before packages/ did.

    Relative to the root. A checkout from before the move keeps ignored files there.
    """
    output = subprocess.check_output(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", *OLD_PLACES],
        cwd=DIMOS_PROJECT_ROOT,
    )
    names = [name for name in output.decode().split("\0") if name]
    # A file deleted from the working tree is still in the index.
    return [Path(name) for name in sorted(names) if (DIMOS_PROJECT_ROOT / name).is_file()]


def is_test_file(file_path: Path) -> bool:
    """A file that pytest reads: `test_*.py`, `*_test.py` or `conftest.py`."""
    stem = file_path.stem
    return stem.startswith("test_") or stem.endswith("_test") or stem == "conftest"


def python_files() -> list[tuple[Path, Path]]:
    """Every first-party Python file that git does not ignore, untracked ones included.

    Each comes with its path as imported, such as `dimos/core/module.py`. That path stays
    the same when the file's source folder moves, so whitelists and messages use it.
    """
    files = []
    for folder, package in source_dirs().items():
        output = subprocess.check_output(
            ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", "*.py"],
            cwd=folder,
        )
        for name in sorted(output.decode().split("\0")):
            # A file deleted from the working tree is still in the index.
            if name and (folder / name).is_file():
                files.append((folder / name, Path(*package.split("."), name)))
    return files
