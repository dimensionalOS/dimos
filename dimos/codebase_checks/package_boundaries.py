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

"""List runtime imports that cross a planned distribution boundary."""

import argparse
import ast
from collections.abc import Iterator
from pathlib import Path

from dimos.codebase_checks.import_paths import is_type_checking, module_name, resolve_from
from dimos.codebase_checks.sources import python_files
from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core import packages
from dimos.core.packages import REQUIRES, owner

WHITELIST = Path(__file__).with_name("package_boundaries_whitelist.txt")


def required_packages(package: str) -> set[str]:
    allowed = {package}
    pending = [package]
    while pending:
        for sibling in REQUIRES[pending.pop()]:
            if sibling not in allowed:
                allowed.add(sibling)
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


def crossings(files: list[tuple[Path, Path]], package: str | None = None) -> set[str]:
    """Each crossing as `<file> -> <module>`. `files` is what `python_files` returns."""
    modules = {module_name(name) for _, name in files}
    modules.update(".".join(parent.parts) for _, name in files for parent in name.parents)
    allowed = {name: required_packages(name) for name in REQUIRES}
    result = set()
    for path, name in files:
        module = module_name(name)
        source = owner(module)
        if source is None or (package and package != source):
            continue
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
                dest = owner(target)
                if dest and dest not in allowed[source]:
                    result.add(f"{name.as_posix()} -> {target}")
    return result


def map_entry(module: str) -> str:
    """The line of the map that gives a module its owner, or the module itself."""
    prefix = module
    while prefix:
        if prefix in packages.MODULE_OWNERS:
            return prefix
        prefix = prefix.rpartition(".")[0]
    return module


def misplaced(files: list[tuple[Path, Path]], root: Path = DIMOS_PROJECT_ROOT) -> list[str]:
    """Files that are not where their package keeps its code.

    A member, `packages/<package>/python/`, holds only files of its package. Once a member
    holds a file of a map line, the root tree holds no file of that line. So a file that a
    pull request adds to the old place of moved code fails.
    """
    placed = [(path.relative_to(root), name, module_name(name)) for path, name in files]
    members: dict[str, set[str]] = {}
    for relative, _, module in placed:
        if relative.parts[0] == "packages":
            members.setdefault(map_entry(module), set()).add(relative.parts[1])
    errors = []
    for relative, name, module in placed:
        package = owner(module)
        if relative.parts[0] == "packages":
            if relative.parts[1] != package:
                errors.append(f"{relative}: the map gives it to {package}")
        elif package in members.get(map_entry(module), ()):
            errors.append(f"{relative}: move it to packages/{package}/python/{name.as_posix()}")
    return errors


def main() -> None:
    names = {name.removeprefix("dimos-"): name for name in REQUIRES}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", choices=sorted(names))
    parser.add_argument("--files", action="store_true", help="list owned files")
    args = parser.parse_args()
    package = names[args.package]
    files = python_files()
    if args.files:
        for path, name in files:
            if owner(module_name(name)) == package:
                print(path.relative_to(DIMOS_PROJECT_ROOT).as_posix())
    else:
        for line in sorted(crossings(files, package)):
            print(line)


if __name__ == "__main__":
    main()
