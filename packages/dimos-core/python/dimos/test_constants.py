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
        ("root/dimos", "root", "root", True),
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
    ids=["linked-install", "checkout", "source-copy", "wheel", "venv-in-another-repository"],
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


@pytest.mark.parametrize(
    ("installed", "imports"),
    [
        ([], True),
        (["dimos-0.0.16.dist-info"], False),
        (["dimos-0.0.16.post1.dist-info"], False),
        # What a checkout installed before the application got its own name.
        (["dimos-0.1.0.dist-info"], True),
        (["dimos_core-0.1.0.dist-info", "dimos_mapping-0.1.0.dist-info"], True),
    ],
    ids=["alone", "old", "old-post-release", "dimos-0.1.0", "packages"],
)
def test_import_stops_next_to_an_old_dimos(
    tmp_path: Path, installed: list[str], imports: bool
) -> None:
    site = tmp_path / "site-packages"
    (site / "dimos").mkdir(parents=True)
    shutil.copy(_PACKAGE_DIR / "__init__.py", site / "dimos")
    for name in installed:
        (site / name).mkdir()

    result = subprocess.run(
        [sys.executable, "-c", "import dimos"],
        cwd=tmp_path,
        env=os.environ | {"PYTHONPATH": str(site)},
        capture_output=True,
        text=True,
    )

    if imports:
        assert result.returncode == 0, result.stderr
    else:
        old = installed[0].removesuffix(".dist-info")
        assert f"ImportError: {old} is installed next to dimos-core, in {site}." in result.stderr
        assert "pip uninstall dimos" in result.stderr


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
        "from importlib.util import find_spec\n"
        "print(*(find_spec(f'dimos.from_a_{name}') is not None for name in ('member', 'copy')))",
        tmp_path,
        _PACKAGE_DIR.parent,
        copy.parent,
        member.parent,
    )

    assert result.split() == ["True", "False"]


def test_members_come_from_the_selected_checkout_and_no_root_tree_is_read(tmp_path: Path) -> None:
    """<repo>/dimos held the code once. A checkout from then keeps what git ignores there."""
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
        f"print(*(find_spec('dimos.' + module_name) is not None for module_name in {names}))",
        tmp_path,
        *paths,
    )

    assert result.split() == ["True", "False", "False", "False"]


@pytest.mark.parametrize("checkout", [True, False], ids=["checkout", "installed"])
def test_working_files_use_the_checkout_or_state_directory(
    tmp_path: Path, checkout: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("PYTHONPATH", link_dimos(tmp_path))
    if checkout:
        (tmp_path / ".git").mkdir()
    state_home = tmp_path / "state"
    monkeypatch.setenv("XDG_STATE_HOME", str(state_home))
    # a Desktop home without a config.yaml, so nothing names a recordings folder
    monkeypatch.setenv("DIMOS_APP", json.dumps({"home": str(tmp_path / "no-desktop")}))
    monkeypatch.delenv("DIMOS_RECORDINGS_DIR", raising=False)

    result = subprocess.check_output(
        [
            sys.executable,
            "-c",
            (
                "import json\nfrom dimos import constants\n"
                "print(json.dumps([constants.IS_CHECKOUT, constants.WRITE_ROOT, constants.LOG_DIR, "
                "constants.RECORDINGS_DIR, constants.DOWNLOADS_DIR], default=str))"
            ),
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


def recordings_dir(env: dict[str, str]) -> tuple[str, str]:
    """RECORDINGS_DIR as a fresh process sees it under `env`, and what it logged."""
    done = subprocess.run(
        [sys.executable, "-c", "from dimos import constants\nprint(constants.RECORDINGS_DIR)"],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return done.stdout.strip(), done.stderr


def test_recordings_go_to_desktops_folder_then_the_variable_then_config_yaml_then_the_write_root(
    tmp_path: Path,
) -> None:
    base = {
        key: value
        for key, value in os.environ.items()
        if key not in ("DIMOS_APP", "DIMOS_RECORDINGS_DIR")
    }
    home, variable = tmp_path / "home", tmp_path / "variable"
    home.mkdir()
    (home / "config.yaml").write_text("recordings:\n  dir: ~/from-config\n")
    app = {"home": str(home)}
    everything = base | {
        "DIMOS_APP": json.dumps(app | {"recordingsDir": "~/from-desktop"}),
        "DIMOS_RECORDINGS_DIR": str(variable),
    }
    assert recordings_dir(everything)[0] == str(Path("~/from-desktop").expanduser())
    # the gateway's DIMOS_APP, without the folder (Desktop leaves it out when recordings.dir is unset)
    no_folder = everything | {"DIMOS_APP": json.dumps(app)}
    assert recordings_dir(no_folder)[0] == str(variable)
    without_variable = {
        key: value for key, value in no_folder.items() if key != "DIMOS_RECORDINGS_DIR"
    }
    assert recordings_dir(without_variable)[0] == str(Path("~/from-config").expanduser())
    # a relative one is under the checkout, as the gateway reads it
    (home / "config.yaml").write_text("recordings:\n  dir: elsewhere/recs\n")
    assert recordings_dir(without_variable)[0] == str(
        dimos.DIMOS_PROJECT_ROOT / "elsewhere" / "recs"
    )
    # a config.yaml that won't read, or has no recordings.dir, is passed over
    for broken in ("recordings: [unclosed\n", "zenoh:\n  gossip: true\n", "just text\n"):
        (home / "config.yaml").write_text(broken)
        assert recordings_dir(without_variable)[0].endswith("recordings")
    shown, logged = recordings_dir(everything | {"DIMOS_APP": "{not json"})
    assert (shown, "DIMOS_APP is not JSON" in logged) == (str(variable), True)


def test_a_bad_config_yaml_is_logged_with_its_path_and_a_missing_one_is_not(tmp_path: Path) -> None:
    base = {
        key: value
        for key, value in os.environ.items()
        if key not in ("DIMOS_APP", "DIMOS_RECORDINGS_DIR")
    }
    env = base | {"DIMOS_APP": json.dumps({"home": str(tmp_path)})}
    assert "config.yaml" not in recordings_dir(env)[1]
    for broken in ("recordings: [unclosed\n", "just text\n"):
        (tmp_path / "config.yaml").write_text(broken)
        assert str(tmp_path / "config.yaml") in recordings_dir(env)[1]
