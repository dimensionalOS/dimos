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
import subprocess

from dimos.codebase_checks.import_paths import is_type_checking, module_name, resolve_from
from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.packages import MODULE_OWNERS, REQUIRES

WHITELIST = Path(__file__).with_name("package_boundaries_whitelist.txt")


def owner(module: str) -> str | None:
    if module == "dimos":
        return MODULE_OWNERS["dimos.__init__"]
    while module:
        if module in MODULE_OWNERS:
            return MODULE_OWNERS[module]
        module = module.rpartition(".")[0]
    return None


def python_files() -> list[Path]:
    """The Python files git does not ignore, untracked ones included, that exist on disk."""
    output = subprocess.check_output(
        [
            "git",
            "ls-files",
            "-z",
            "--cached",
            "--others",
            "--exclude-standard",
            "--",
            "dimos/*.py",
            "experimental/gateway/*.py",
        ],
        cwd=DIMOS_PROJECT_ROOT,
    )
    paths = [Path(path.decode()) for path in output.split(b"\0") if path]
    return [path for path in paths if (DIMOS_PROJECT_ROOT / path).is_file()]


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


def crossings(files: list[Path], package: str | None = None) -> set[str]:
    modules = {module_name(path) for path in files}
    modules.update(".".join(parent.parts) for path in files for parent in path.parents)
    allowed = {name: required_packages(name) for name in REQUIRES}
    result = set()
    for path in files:
        module = module_name(path)
        source = owner(module)
        if source is None or (package and package != source):
            continue
        tree = ast.parse((DIMOS_PROJECT_ROOT / path).read_bytes(), filename=str(path))
        for node in runtime_imports(tree):
            if isinstance(node, ast.ImportFrom):
                base = resolve_from(module, path.name == "__init__.py", node.level, node.module)
                targets = [
                    f"{base}.{a.name}" if f"{base}.{a.name}" in modules else base
                    for a in node.names
                ]
            else:
                targets = [a.name for a in node.names]
            for target in targets:
                dest = owner(target)
                if dest and dest not in allowed[source]:
                    result.add(f"{path.as_posix()} -> {target}")
    return result


def main() -> None:
    packages = {name.removeprefix("dimos-"): name for name in REQUIRES}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", choices=sorted(packages))
    parser.add_argument("--files", action="store_true", help="list owned files")
    args = parser.parse_args()
    package = packages[args.package]
    files = python_files()
    if args.files:
        for path in sorted(files):
            if owner(module_name(path)) == package:
                print(path.as_posix())
    else:
        for line in sorted(crossings(files, package)):
            print(line)


if __name__ == "__main__":
    main()
