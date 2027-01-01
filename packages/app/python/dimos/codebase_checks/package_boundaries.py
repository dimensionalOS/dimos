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

"""List runtime imports that cross the boundary of a package.

`files` is what `python_files` returns. A file belongs to the package whose folder holds
it, `packages/<package>/python/`, and a package requires what its `pyproject.toml` names.
"""

import argparse
import ast
from collections import Counter, defaultdict
from collections.abc import Iterator
from pathlib import Path

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name

from dimos.codebase_checks.import_paths import is_type_checking, module_name, resolve_from
from dimos.codebase_checks.sources import python_files, read_toml
from dimos.constants import DIMOS_PROJECT_ROOT

WHITELIST = Path(__file__).with_name("package_boundaries_whitelist.txt")
CORE = "dimos-core"


def source_folder(path: Path, name: Path) -> Path:
    """`packages/<package>/python` of a file, given its path as imported."""
    return path.parents[len(name.parts) - 1]


def owners(files: list[tuple[Path, Path]]) -> dict[str, str]:
    """The package of every module."""
    return {module_name(name): source_folder(path, name).parent.name for path, name in files}


def requirements(files: list[tuple[Path, Path]]) -> dict[str, set[str]]:
    """What each package may import: itself and what it requires, also through another."""
    direct = {}
    for folder in {source_folder(path, name) for path, name in files}:
        project = read_toml(folder / "pyproject.toml")["project"]
        direct[folder.parent.name] = {
            canonicalize_name(Requirement(line).name) for line in project.get("dependencies", [])
        }
    allowed = {}
    for package in direct:
        allowed[package] = {package}
        pending = [package]
        while pending:
            # A library, or a package without a Python file, names no further package here.
            for sibling in direct.get(pending.pop(), ()):
                if sibling not in allowed[package]:
                    allowed[package].add(sibling)
                    pending.append(sibling)
    return allowed


def runtime_imports(node: ast.AST) -> Iterator[ast.Import | ast.ImportFrom]:
    if isinstance(node, (ast.Import, ast.ImportFrom)):
        yield node
        return
    if isinstance(node, ast.If) and is_type_checking(node.test):
        for stmt in node.orelse:
            yield from runtime_imports(stmt)
        return
    for child in ast.iter_child_nodes(node):
        if isinstance(child, (ast.stmt, ast.ExceptHandler, ast.match_case)):
            yield from runtime_imports(child)


def package_imports(files: list[tuple[Path, Path]]) -> Iterator[tuple[Path, str, str, str]]:
    """Each import of a module of a package: the file, its package, the module, its package.

    The file comes as its path as imported.
    """
    owner = owners(files)
    modules = set(owner)
    modules.update(".".join(parent.parts) for _, name in files for parent in name.parents)
    for path, name in files:
        module = module_name(name)
        source = owner[module]
        tree = ast.parse(path.read_bytes(), filename=str(path))
        for node in runtime_imports(tree):
            if isinstance(node, ast.ImportFrom):
                base = resolve_from(module, path.name == "__init__.py", node.level, node.module)
                targets = [
                    f"{base}.{alias.name}" if f"{base}.{alias.name}" in modules else base
                    for alias in node.names
                ]
            else:
                targets = [alias.name for alias in node.names]
            for target in targets:
                if dest := owner.get(target):
                    yield name, source, target, dest


def crossings(files: list[tuple[Path, Path]], package: str | None = None) -> set[str]:
    """Each crossing as `<file> -> <module>`."""
    allowed = requirements(files)
    return {
        f"{name.as_posix()} -> {target}"
        for name, source, target, dest in package_imports(files)
        if dest not in allowed[source] and package in (None, source)
    }


def shared(files: list[tuple[Path, Path]], package: str) -> list[str]:
    """The modules of a package that other packages import, and from how many files.

    A module that imports only core, and that another package uses as an option, may have to
    belong to dimos-contracts (rule 3).
    """
    allowed = requirements(files)
    users: defaultdict[str, Counter[str]] = defaultdict(Counter)
    needs: defaultdict[str, set[str]] = defaultdict(set)
    for name, source, target, dest in set(package_imports(files)):
        if source == package:
            needs[module_name(name)].add(dest)
        elif dest == package:
            users[target][source] += 1
    lines = []
    for module, counts in sorted(users.items(), key=lambda item: (-item[1].total(), item[0])):
        only_core = " (imports only core)" if needs[module] <= {CORE} else ""
        importers = [
            f"{source} {count}" + ("" if package in allowed[source] else " as an option")
            for source, count in sorted(counts.items())
        ]
        lines.append(f"{module}{only_core}: {', '.join(importers)}")
    return lines


def left_behind(files: list[Path]) -> list[str]:
    """Files in the folders of the root that held the code before it moved into packages/.

    `files` are relative to the root. A pull request from before the move adds its files
    there without a conflict, and nothing reads them.
    """
    return [f"{file}: move it to packages/<package>/python/{file}" for file in files]


def main() -> None:
    files = python_files()
    names = {name.removeprefix("dimos-"): name for name in requirements(files)}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", choices=sorted(names))
    listing = parser.add_mutually_exclusive_group()
    listing.add_argument("--files", action="store_true", help="list owned files")
    listing.add_argument(
        "--shared", action="store_true", help="list the modules that other packages import"
    )
    args = parser.parse_args()
    package = names[args.package]
    if args.files:
        for path, name in files:
            if source_folder(path, name).parent.name == package:
                print(path.relative_to(DIMOS_PROJECT_ROOT).as_posix())
    elif args.shared:
        for line in shared(files, package):
            print(line)
    else:
        for line in sorted(crossings(files, package)):
            print(line)


if __name__ == "__main__":
    main()
