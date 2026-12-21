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

"""What may sit below packages/ (rules 11 and 12 of docs/development/packages.md)."""

from pathlib import Path
import subprocess
from typing import Any

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name
import pytest

from dimos.codebase_checks.sources import read_toml
from dimos.constants import DIMOS_PROJECT_ROOT

FOLDERS = ("python", "crates", "native_cpp", "msgs", "docs")
PRIVATE = "Private :: Do Not Upload"


def package_files(root: Path) -> list[Path]:
    """The files below packages/ that git does not ignore, untracked ones included."""
    output = subprocess.check_output(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", "packages"],
        cwd=root,
    )
    # A file deleted from the working tree is still in the index.
    return [Path(name) for name in output.decode().split("\0") if name and (root / name).is_file()]


def layout_errors(root: Path, files: list[Path]) -> list[str]:
    """`files` are relative to `root` and below packages/."""
    errors = []
    projects, crates = set(), set()
    # Any other folder of a package with a pyproject.toml of its own is an isolated Python project.
    isolated = {
        file.parent for file in files if len(file.parts) == 4 and file.name == "pyproject.toml"
    }
    for file in files:
        parts = file.parts
        if len(parts) >= 4 and parts[2] not in FOLDERS and Path(*parts[:3]) in isolated:
            continue
        if len(parts) < 4 or parts[2] not in FOLDERS:
            errors.append(
                f"{file}: a package folder holds only {', '.join(FOLDERS)}"
                " and isolated Python projects"
            )
            continue
        package, folder, rest = parts[1], parts[2], parts[3:]
        if folder == "python":
            projects.add(package)
            if file.name == "Cargo.toml" or file.suffix == ".lcm":
                errors.append(f"{file}: a crate goes into crates/, a message into msgs/")
        elif folder == "crates" and len(rest) > 1:
            crates.add(Path(*parts[:4]))
        elif (
            folder == "crates"
            and file.name not in ("README.md", "flake.lock")
            and file.suffix != ".nix"
        ):
            errors.append(
                f"{file}: crates/ holds one folder per crate, a README.md and shared .nix files with their flake.lock"
            )
        elif folder == "msgs" and (len(rest) != 2 or file.suffix != ".lcm"):
            errors.append(f"{file}: msgs/ holds <lcm package>/<Type>.lcm")
    for package in sorted(projects):
        errors.extend(project_errors(root, package))
    for crate in sorted(crates):
        manifest = root / crate / "Cargo.toml"
        name = read_toml(manifest).get("package", {}).get("name") if manifest.is_file() else None
        if name != crate.name:
            errors.append(f"{crate / 'Cargo.toml'}: name the crate {crate.name}")
    return errors


def project_errors(root: Path, package: str) -> list[str]:
    pyproject = root / "packages" / package / "python" / "pyproject.toml"
    if not pyproject.is_file():
        return [f"packages/{package}/python: no pyproject.toml"]
    project = read_toml(pyproject).get("project", {})
    errors = []
    if project.get("name") != package:
        errors.append(f"packages/{package}/python/pyproject.toml: name it {package}")
    private = PRIVATE in project.get("classifiers", [])
    if package.startswith("dimos-") and private:
        errors.append(f"packages/{package}: a dimos- package is public, remove {PRIVATE}")
    if not package.startswith("dimos-") and not private:
        errors.append(f"packages/{package}: a package without dimos- is private, add {PRIVATE}")
    return errors


def pyprojects(root: Path) -> list[Path]:
    return [root / "pyproject.toml", *sorted(root.glob("packages/*/python/pyproject.toml"))]


def requirements(config: dict[str, Any]) -> list[Requirement]:
    project = config.get("project", {})
    lines = [
        *project.get("dependencies", []),
        *(line for extra in project.get("optional-dependencies", {}).values() for line in extra),
        *(
            line
            for group in config.get("dependency-groups", {}).values()
            for line in group
            if isinstance(line, str)
        ),
    ]
    return [Requirement(line) for line in lines]


@pytest.mark.parametrize(
    "files, expected",
    [
        pytest.param({}, [], id="a valid package"),
        pytest.param(
            {"packages/dimos-core/notes.md": ""},
            [
                "packages/dimos-core/notes.md: a package folder holds only python, crates, native_cpp, msgs, docs and isolated Python projects"
            ],
            id="a file directly in a package folder",
        ),
        pytest.param(
            {
                "packages/dimos-core/runtime/pyproject.toml": "",
                "packages/dimos-core/runtime/x/run.py": "",
            },
            [],
            id="an isolated Python project",
        ),
        pytest.param(
            {"packages/dimos-core/runtime/x/run.py": ""},
            [
                "packages/dimos-core/runtime/x/run.py: a package folder holds only python, crates, native_cpp, msgs, docs and isolated Python projects"
            ],
            id="a folder without a pyproject.toml",
        ),
        pytest.param(
            {"packages/tools/python/pyproject.toml": '[project]\nname = "tools"\n'},
            [f"packages/tools: a package without dimos- is private, add {PRIVATE}"],
            id="a private package without the classifier",
        ),
        pytest.param(
            {
                "packages/dimos-tools/python/pyproject.toml": (
                    f'[project]\nname = "dimos-tools"\nclassifiers = ["{PRIVATE}"]\n'
                )
            },
            [f"packages/dimos-tools: a dimos- package is public, remove {PRIVATE}"],
            id="a public package with the classifier",
        ),
        pytest.param(
            {"packages/dimos-core/python/dimos/rust/Cargo.toml": ""},
            [
                "packages/dimos-core/python/dimos/rust/Cargo.toml: "
                "a crate goes into crates/, a message into msgs/"
            ],
            id="a crate below python",
        ),
        pytest.param(
            {"packages/dimos-core/python/dimos/msgs/Vector3.lcm": ""},
            [
                "packages/dimos-core/python/dimos/msgs/Vector3.lcm: "
                "a crate goes into crates/, a message into msgs/"
            ],
            id="a message below python",
        ),
        pytest.param(
            {"packages/dimos-core/crates/dimos-module/Cargo.toml": '[package]\nname = "other"\n'},
            ["packages/dimos-core/crates/dimos-module/Cargo.toml: name the crate dimos-module"],
            id="a crate named unlike its folder",
        ),
        pytest.param(
            {
                "packages/dimos-core/crates/dimos-module/Cargo.toml": (
                    '[package]\nname = "dimos-module"\n'
                ),
                "packages/dimos-core/crates/dimos-module/py/Cargo.toml": "",
                "packages/dimos-core/crates/dimos-module/tests/Point.lcm": "",
            },
            [],
            id="what is inside a crate is the crate's business",
        ),
        pytest.param(
            {
                "packages/dimos-core/crates/README.md": "",
                "packages/dimos-core/crates/fixtures.nix": "",
            },
            [],
            id="a readme and a nix file that the crates share",
        ),
        pytest.param(
            {"packages/dimos-core/crates/notes.md": ""},
            [
                "packages/dimos-core/crates/notes.md: "
                "crates/ holds one folder per crate, a README.md and shared .nix files with their flake.lock"
            ],
            id="another file directly in crates",
        ),
        pytest.param(
            {"packages/dimos-core/msgs/Vector3.lcm": ""},
            ["packages/dimos-core/msgs/Vector3.lcm: msgs/ holds <lcm package>/<Type>.lcm"],
            id="a message without its lcm package",
        ),
        pytest.param(
            {"packages/dimos-core/python/pyproject.toml": '[project]\nname = "core"\n'},
            ["packages/dimos-core/python/pyproject.toml: name it dimos-core"],
            id="a distribution named unlike its folder",
        ),
    ],
)
def test_layout_errors(files: dict[str, str], expected: list[str], tmp_path: Path) -> None:
    tree = {
        "packages/dimos-core/python/pyproject.toml": '[project]\nname = "dimos-core"\n',
        "packages/dimos-core/msgs/geometry_msgs/Vector3.lcm": "",
        **files,
    }
    for name, text in tree.items():
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_text(text)
    assert layout_errors(tmp_path, [Path(name) for name in tree]) == expected


def test_package_layout() -> None:
    errors = layout_errors(DIMOS_PROJECT_ROOT, package_files(DIMOS_PROJECT_ROOT))
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])


def test_only_the_root_configures_pytest() -> None:
    members = pyprojects(DIMOS_PROJECT_ROOT)[1:]
    assert [path for path in members if "pytest" in read_toml(path).get("tool", {})] == []


def test_members_share_one_version() -> None:
    # The root is no package: it has no version, and the workspace gives it the members.
    members = pyprojects(DIMOS_PROJECT_ROOT)[1:]
    core = DIMOS_PROJECT_ROOT / "packages/dimos-core/python/pyproject.toml"
    version = read_toml(core)["project"]["version"]
    names = {canonicalize_name(read_toml(path)["project"]["name"]) for path in members}
    errors = [
        f"{path.relative_to(DIMOS_PROJECT_ROOT)}: version {read_toml(path)['project']['version']}"
        for path in members
        if read_toml(path)["project"]["version"] != version
    ]
    for path in members:
        for requirement in requirements(read_toml(path)):
            if canonicalize_name(requirement.name) in names and str(requirement.specifier) != (
                f"=={version}"
            ):
                errors.append(f"{path.relative_to(DIMOS_PROJECT_ROOT)}: pin {requirement}")
    assert not errors, "\n".join(["", *errors, f"Every member is {version}, pinned exactly."])
