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

import os
from pathlib import Path
import subprocess
import sys

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT


def _collect(root: Path, *options: str) -> subprocess.CompletedProcess[str]:
    """Collect the tests below `root` in a new pytest session that uses the repository conftest."""
    (root / "conftest.py").symlink_to(DIMOS_PROJECT_ROOT / "conftest.py")
    # This is a new pytest controller, not an outer xdist worker. Give it its
    # own run ID so its watchdog cannot sweep the parent session's workers.
    env = {key: value for key, value in os.environ.items() if not key.startswith("PYTEST_XDIST_")}
    return subprocess.run(
        [sys.executable, "-m", "pytest", "--collect-only", "--color=no", *options],
        cwd=root,
        env={**env, "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1", "PYTEST_ADDOPTS": ""},
        capture_output=True,
        text=True,
        timeout=30,
    )


@pytest.mark.parametrize(
    "options, missing_marker, expected_exit, expected_summary",
    [
        ([], "web_browser", 0, "collected 1 item / 1 skipped"),
        (["--error-for-skips"], "web_browser", 2, "1 test collected, 1 error"),
        # -m cannot filter a module that skipped at import, so its source decides.
        (
            ["--error-for-skips", "-m", "self_hosted_large"],
            "web_browser",
            0,
            "collected 1 item / 1 skipped",
        ),
        (
            ["--error-for-skips", "-m", "self_hosted_large"],
            "self_hosted_large",
            2,
            "1 test collected, 1 error",
        ),
    ],
)
def test_collection_import_skips_respect_error_for_skips(
    tmp_path: Path,
    options: list[str],
    missing_marker: str,
    expected_exit: int,
    expected_summary: str,
) -> None:
    (tmp_path / "pytest.ini").write_text("[pytest]\n")
    (tmp_path / "test_missing.py").write_text(
        "import pytest\n"
        f"pytestmark = pytest.mark.{missing_marker}\n"
        'pytest.importorskip("missing_ticket_010_dependency")\n'
    )
    (tmp_path / "test_present.py").write_text(
        "import pytest\n"
        "pytestmark = pytest.mark.self_hosted_large\n"
        "def test_present():\n    assert True\n"
    )

    result = _collect(tmp_path, "-p", "pytest_error_for_skips", "-ra", *options)

    assert result.returncode == expected_exit, result.stdout + result.stderr
    assert expected_summary in result.stdout
    assert "missing_ticket_010_dependency" in result.stdout


@pytest.mark.parametrize(
    "paths, collected",
    [
        ((), {"packages/member/python"}),
        (("packages", "native"), {"packages/member/python"}),
    ],
    ids=["testpaths", "packages and native by hand"],
)
def test_collection_skips_nested_projects_but_not_workspace_members(
    tmp_path: Path, paths: tuple[str, ...], collected: set[str]
) -> None:
    (tmp_path / "pyproject.toml").symlink_to(DIMOS_PROJECT_ROOT / "pyproject.toml")
    member = "packages/member/python"
    # Projects with their own pyproject.toml that are not workspace members.
    nested = [
        "packages/member/python/isolated",
        "packages/member/crates/y/py",
        "packages/member/native_python/x",
    ]
    # A checkout from before the code moved into packages/ still has the two old places.
    for folder in ["dimos", "experimental/gateway/tests", member, *nested]:
        (tmp_path / folder).mkdir(parents=True)
        (tmp_path / folder / "test_it.py").write_text("def test_it():\n    assert True\n")
    for project in [member, *nested]:
        (tmp_path / project / "pyproject.toml").write_text("[project]\nname = 'x'\n")

    # The subprocess disables third-party plugins, so omit their command-line options.
    result = _collect(tmp_path, "-o", "addopts=--import-mode=importlib", "-q", *paths)

    assert result.returncode == 0, result.stdout + result.stderr
    found = {line.split("::")[0] for line in result.stdout.splitlines() if "::" in line}
    assert found == {f"{folder}/test_it.py" for folder in collected}


def test_collection_imports_a_package_split_across_source_trees(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "pyproject.toml").symlink_to(DIMOS_PROJECT_ROOT / "pyproject.toml")
    trees = {"root": tmp_path, "member": tmp_path / "packages/member/python"}
    for name, tree in trees.items():
        package = tree / "split_package"
        package.mkdir(parents=True)
        (package / f"{name}.py").write_text("")
        (package / f"test_{name}.py").write_text(
            "from split_package import member, root\n\ndef test_it():\n    assert True\n"
        )
    # Installed packages put their source trees on the import path.
    paths = os.pathsep.join(str(tree) for tree in trees.values())
    monkeypatch.setenv("PYTHONPATH", paths, prepend=os.pathsep)

    result = _collect(
        tmp_path, "-o", "addopts=--import-mode=importlib", "-q", "split_package", "packages"
    )

    assert result.returncode == 0, result.stdout + result.stderr
    assert "split_package/test_root.py::test_it" in result.stdout
    assert "packages/member/python/split_package/test_member.py::test_it" in result.stdout
