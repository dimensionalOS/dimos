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

"""Each dimos/packages/*/utils/*.py lists its dependencies in a PEP 723 header; its package has an extra of the same name and deps, so one util installs and imports without the rest."""

from __future__ import annotations

import ast
from fnmatch import fnmatch
from functools import cache
from importlib.metadata import packages_distributions
import os
from pathlib import Path
import re
import subprocess
import sys

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name
import pytest

try:
    import tomllib
except ImportError:  # Python 3.10
    import tomli as tomllib

REPO = Path(__file__).resolve().parents[2]
PACKAGES = REPO / "dimos" / "packages"
UTILS = sorted(p for p in PACKAGES.glob("*/utils/*.py") if not p.name.startswith(("test_", "__")))
HEADER = re.compile(r"(?m)^# /// script$\s(?P<content>(^#(| .*)$\s)+)^# ///$")


def header_deps(util: Path) -> list[str]:
    match = HEADER.search(util.read_text())
    assert match, f"{util.relative_to(REPO)} has no PEP 723 '# /// script' header"
    toml = "".join(
        line[2:] if line.startswith("# ") else line[1:]
        for line in match["content"].splitlines(keepends=True)
    )
    return list(tomllib.loads(toml).get("dependencies", []))


def owning_pyproject(util: Path) -> Path:
    return next(d / "pyproject.toml" for d in util.parents if (d / "pyproject.toml").exists())


def module_of(path: Path) -> str:
    return ".".join(path.relative_to(REPO).with_suffix("").parts)


@cache
def workspace() -> dict[str, dict]:
    """Every workspace distribution's pyproject, by canonical name."""
    pyprojects = [REPO / "pyproject.toml", *PACKAGES.glob("**/pyproject.toml")]
    loaded = (tomllib.loads(p.read_text()) for p in pyprojects)
    return {canonicalize_name(d["project"]["name"]): d for d in loaded}


def first_party_dist(module: str) -> str:
    """The workspace distribution that ships a dimos module: the most specific include pattern matching it."""
    best = ("", "dimos")
    for name, data in workspace().items():
        find = data.get("tool", {}).get("setuptools", {}).get("packages", {}).get("find", {})
        if any(fnmatch(module, pattern) for pattern in find.get("exclude", [])):
            continue
        for pattern in find.get("include", []):
            if fnmatch(module, pattern) and len(pattern) > len(best[0]):
                best = (pattern, name)
    return best[1]


def top_level_imports(path: Path) -> set[str]:
    """Modules a file imports when it loads; imports in functions, `if TYPE_CHECKING:`, try or with blocks (optional ones) don't count."""
    names: set[str] = set()
    body = list(ast.parse(path.read_text()).body)
    while body:
        node = body.pop()
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module != "__future__":
            names.add(node.module)
        elif isinstance(node, ast.If) and "TYPE_CHECKING" not in ast.unparse(node.test):
            body += node.body + node.orelse
    return names


def needed_dists(util: Path) -> set[str]:
    """Distributions the util's load needs: its own third-party imports and those of the sibling utils it imports, and the other workspace distributions it imports from."""
    own = canonicalize_name(workspace_name(owning_pyproject(util)))
    third_party = packages_distributions()
    needed: set[str] = set()
    seen: set[Path] = set()
    todo = [util]
    while todo:
        path = todo.pop()
        if path in seen:
            continue
        seen.add(path)
        for module in top_level_imports(path):
            top = module.split(".")[0]
            if top in sys.stdlib_module_names:
                continue
            if top != "dimos":
                assert top in third_party, (
                    f"{path.name} imports {top}, which no installed distribution provides"
                )
                needed.add("|".join(sorted(canonicalize_name(d) for d in third_party[top])))
            elif (
                sibling := REPO.joinpath(*module.split(".")).with_suffix(".py")
            ).parent == util.parent:
                todo.append(sibling)
            elif (dist := first_party_dist(module)) != own:
                needed.add(dist)
    return needed


def workspace_name(pyproject: Path) -> str:
    return tomllib.loads(pyproject.read_text())["project"]["name"]


def expand(requirements: list[str]) -> list[str]:
    """Third-party requirements for these, with each workspace distribution replaced by its own requirements."""
    out: list[str] = []
    for line in requirements:
        req = Requirement(line)
        if req.marker and not req.marker.evaluate():
            continue
        data = workspace().get(canonicalize_name(req.name))
        if data is None:
            out.append(line)
            continue
        out += expand(data["project"].get("dependencies", []))
        for extra in req.extras:
            out += expand(data["project"].get("optional-dependencies", {})[extra])
    return out


@pytest.mark.parametrize("util", UTILS, ids=module_of)
def test_extra_matches_header(util: Path) -> None:
    extras = tomllib.loads(owning_pyproject(util).read_text())["project"].get(
        "optional-dependencies", {}
    )
    name = canonicalize_name(util.stem)
    assert extras.get(name) == header_deps(util), (
        f"{owning_pyproject(util).relative_to(REPO)}'s [project.optional-dependencies] {name} must be {header_deps(util)!r}, as {util.name}'s header says"
    )


@pytest.mark.parametrize("util", UTILS, ids=module_of)
def test_header_covers_imports(util: Path) -> None:
    listed = {canonicalize_name(Requirement(d).name) for d in header_deps(util)}
    missing = [dists for dists in needed_dists(util) if not listed & set(dists.split("|"))]
    assert not missing, f"{util.name} imports from {missing} at load, which its header doesn't list"


@pytest.mark.parametrize("utils_dir", sorted({u.parent for u in UTILS}), ids=lambda d: module_of(d))
def test_utils_package_imports_nothing(utils_dir: Path) -> None:
    init = utils_dir / "__init__.py"
    assert not init.exists() or not init.read_text().strip(), (
        f"{init.relative_to(REPO)} must stay empty: importing one util would load the others"
    )


@pytest.mark.parametrize("util", UTILS, ids=module_of)
def test_imports_with_only_its_extra(util: Path, tmp_path: Path) -> None:
    """A fresh venv with only the header's deps (dimos and other workspace distributions as their own deps, their code from this checkout) imports the util."""
    venv = tmp_path / "venv"
    python = venv / "bin" / "python"
    subprocess.run(["uv", "venv", "-q", "--python", sys.executable, str(venv)], check=True)
    requirements = expand(header_deps(util))
    if requirements:
        subprocess.run(
            ["uv", "pip", "install", "-q", "--python", str(python), *requirements], check=True
        )
    env = {
        k: v for k, v in os.environ.items() if k not in ("VIRTUAL_ENV", "PYTHONPATH", "PYTHONHOME")
    }
    result = subprocess.run(
        [str(python), "-c", f"import {module_of(util)}"],
        cwd=tmp_path,
        env={**env, "PYTHONPATH": str(REPO)},
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, (
        f"{module_of(util)} didn't import with only {requirements}:\n{result.stderr}"
    )
