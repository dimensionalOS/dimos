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

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

import dimos
from dimos.utils.testing.install import link_dimos

_PACKAGE_DIR = Path(dimos.__path__[0])


def _run(code: str, tmp_path: Path, *path: Path) -> str:
    """Run `code` in a new interpreter that looks for dimos in `path` first."""
    env = os.environ | {"PYTHONPATH": os.pathsep.join(map(str, path))}
    return subprocess.check_output([sys.executable, "-c", code], cwd=tmp_path, env=env, text=True)


@pytest.mark.parametrize(
    ("package_dir", "git_dir", "root", "is_checkout"),
    [
        ("repo/dimos", "repo", "repo", True),
        ("repo/packages/dimos-core/python/dimos", "repo", "repo", True),
        ("copy/packages/dimos-core/python/dimos", None, "copy", False),
        ("site-packages/dimos", None, "site-packages", False),
        (
            "repo/.venv/lib/python3.12/site-packages/dimos",
            "repo",
            "repo/.venv/lib/python3.12/site-packages",
            False,
        ),
    ],
    ids=["checkout", "workspace-member", "source-copy", "wheel", "venv-in-another-repository"],
)
def test_project_root_is_the_checkout_or_the_install_folder(
    tmp_path: Path, package_dir: str, git_dir: str | None, root: str, is_checkout: bool
) -> None:
    package = tmp_path / package_dir
    package.mkdir(parents=True)
    shutil.copy(_PACKAGE_DIR / "__init__.py", package)
    if git_dir:
        (tmp_path / git_dir / ".git").mkdir()

    result = _run(
        "import json, dimos\nprint(json.dumps([str(dimos.DIMOS_PROJECT_ROOT), dimos.IS_CHECKOUT]))",
        tmp_path,
        package.parent,
    )

    assert json.loads(result) == [str(tmp_path / root), is_checkout]


def test_other_packages_of_the_install_are_merged_but_a_second_copy_is_not(
    tmp_path: Path,
) -> None:
    member = tmp_path / "member/dimos"
    member.mkdir(parents=True)
    (member / "from_a_member.py").touch()
    copy = tmp_path / "copy/dimos"
    copy.mkdir(parents=True)
    (copy / "__init__.py").touch()
    (copy / "from_a_copy.py").touch()

    result = _run(
        "import importlib.util as u\n"
        "print(*(u.find_spec(f'dimos.from_a_{name}') is not None for name in ('member', 'copy')))",
        tmp_path,
        _PACKAGE_DIR.parent,
        copy.parent,
        member.parent,
    )

    assert result.split() == ["True", "False"]


def test_members_and_root_trees_come_from_the_selected_checkout(tmp_path: Path) -> None:
    paths = []
    for name in ("active", "other"):
        repo = tmp_path / name
        core = repo / "packages/dimos-core/python/dimos"
        member = repo / "packages/dimos-extra/python/dimos"
        tree = repo / "dimos"
        for folder in (core, member, tree):
            folder.mkdir(parents=True)
        (repo / ".git").touch()  # A linked worktree has a .git file.
        shutil.copy(_PACKAGE_DIR / "__init__.py", core)
        (member / f"{name}_member.py").touch()
        (tree / f"{name}_root.py").touch()
        paths.extend([core.parent, member.parent, repo])

    names = ("active_member", "active_root", "other_member", "other_root")
    result = _run(
        "from importlib.util import find_spec\n"
        f"print(*(find_spec('dimos.' + n) is not None for n in {names}))",
        tmp_path,
        *paths,
    )

    assert result.split() == ["True", "True", "False", "False"]


@pytest.mark.parametrize("checkout", [True, False], ids=["checkout", "installed"])
def test_working_files_use_the_checkout_or_state_directory(
    tmp_path: Path, checkout: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("PYTHONPATH", link_dimos(tmp_path))
    if checkout:
        (tmp_path / ".git").mkdir()
    state_home = tmp_path / "state"
    monkeypatch.setenv("XDG_STATE_HOME", str(state_home))

    result = subprocess.check_output(
        [
            sys.executable,
            "-c",
            "import json\nfrom dimos import constants as c\n"
            "print(json.dumps([c.IS_CHECKOUT, c.WRITE_ROOT, c.LOG_DIR, c.RECORDINGS_DIR, "
            "c.DOWNLOADS_DIR], default=str))",
        ],
        cwd=tmp_path,
        text=True,
    )

    root = tmp_path if checkout else state_home / "dimos"
    assert json.loads(result) == [
        checkout,
        str(root),
        str(root / "logs"),
        str(root / "recordings"),
        str(root / "downloads"),
    ]
