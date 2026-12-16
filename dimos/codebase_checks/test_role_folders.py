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

"""A module, a blueprint and a Spec protocol sit below the role folder of their kind.

The files that did not when the rule came are in role_folders_exceptions.txt. See rule 13
of docs/development/packages.md.
"""

import ast
from pathlib import Path

import pytest

from dimos.codebase_checks.sources import dimos_dirs
from dimos.robot.test_all_blueprints_generation import find_definitions

EXCEPTIONS = Path(__file__).with_name("role_folders_exceptions.txt")
# The role folders that the check knows, with what a file below each may define.
ROLES = {"modules": "module", "blueprints": "blueprint", "protocols": "Spec protocol"}


def spec_protocols(path: Path) -> list[str]:
    """The classes of a file with `Spec` among their bases. A test file has none that count."""
    if path.name.startswith("test_") or path.name == "conftest.py":
        return []
    tree = ast.parse(path.read_bytes(), filename=str(path))
    return [
        node.name
        for node in tree.body
        if isinstance(node, ast.ClassDef)
        and any(ast.unparse(base).rpartition(".")[2] == "Spec" for base in node.bases)
    ]


def home(folders: list[str]) -> str:
    """The folder that the role folders of a file go below.

    That is the folder of the file. For a file in the role folder of another kind it is the
    folder which holds that one.
    """
    for index, folder in enumerate(folders):
        if folder in ROLES:
            return "/".join(folders[:index])
    return "/".join(folders)


def misplaced(roots: list[Path]) -> dict[str, list[str]]:
    """Each file that defines something outside its role folder, with a message per name.

    A file is named by its path as imported, such as `dimos/mapping/costmapper.py`.
    """
    result: dict[str, list[str]] = {}
    for module, path, _, blueprints, modules in find_definitions(roots):
        folders = module.split(".")[:-1]
        file = "/".join([*folders, path.name])
        defined = {"modules": modules, "blueprints": blueprints, "protocols": spec_protocols(path)}
        messages = [
            f"{file} defines the {ROLES[folder]} {name} outside a {folder}/ folder. "
            f"New {ROLES[folder]}s go in {home(folders)}/{folder}/."
            for folder, names in defined.items()
            if folder not in folders
            for name in names
        ]
        if messages:
            result[file] = messages
    return result


def errors(found: dict[str, list[str]], listed: set[str]) -> list[str]:
    """Compare the files that break the rule with the list of exceptions, both ways."""
    return [
        *(message for file in sorted(found.keys() - listed) for message in found[file]),
        *(
            f"{file} is in {EXCEPTIONS.name}, but it defines nothing outside a role folder. "
            "Remove its line."
            for file in sorted(listed - found.keys())
        ),
    ]


MODULE = "class Foo(Module): pass\n"
BLUEPRINT = "x = autoconnect()\n"
SPEC = "class FooSpec(Spec, Protocol): pass\n"
CASES = [
    pytest.param(
        "dimos/mapping/foo.py",
        MODULE,
        [
            "dimos/mapping/foo.py defines the module Foo outside a modules/ folder. "
            "New modules go in dimos/mapping/modules/."
        ],
        id="a module next to the other files",
    ),
    pytest.param("dimos/mapping/modules/foo.py", MODULE, [], id="a module in modules/"),
    pytest.param(
        "dimos/mapping/demo_x.py",
        BLUEPRINT,
        [
            "dimos/mapping/demo_x.py defines the blueprint x outside a blueprints/ folder. "
            "New blueprints go in dimos/mapping/blueprints/."
        ],
        id="a blueprint next to the other files",
    ),
    pytest.param("dimos/mapping/blueprints/x.py", BLUEPRINT, [], id="a blueprint in blueprints/"),
    pytest.param(
        "dimos/mapping/foo_spec.py",
        SPEC,
        [
            "dimos/mapping/foo_spec.py defines the Spec protocol FooSpec outside a protocols/ "
            "folder. New Spec protocols go in dimos/mapping/protocols/."
        ],
        id="a Spec protocol next to the other files",
    ),
    pytest.param("dimos/mapping/protocols/foo.py", SPEC, [], id="a Spec protocol in protocols/"),
    pytest.param(
        "dimos/robot/manipulators/xarm/blueprints/x.py",
        BLUEPRINT,
        [],
        id="the role folders of one part of a package",
    ),
    pytest.param(
        "dimos/mapping/blueprints/x.py",
        MODULE + "x = Foo.blueprint()\n",
        [
            "dimos/mapping/blueprints/x.py defines the module Foo outside a modules/ folder. "
            "New modules go in dimos/mapping/modules/."
        ],
        id="a module in blueprints/",
    ),
    pytest.param(
        "dimos/mapping/occupancy.py",
        "class Grid: pass\nclass Planner(Protocol): pass\ndef plan(): pass\n",
        [],
        id="helpers and types have no role folder",
    ),
    pytest.param("dimos/mapping/test_foo.py", MODULE + SPEC, [], id="a test file"),
    pytest.param(
        "dimos/mapping/test_foo.py",
        BLUEPRINT,
        [
            "dimos/mapping/test_foo.py defines the blueprint x outside a blueprints/ folder. "
            "New blueprints go in dimos/mapping/blueprints/."
        ],
        id="a blueprint that a test file adds to the registry",
    ),
    pytest.param("dimos/core/foo.py", MODULE, [], id="a framework class of core"),
]


@pytest.mark.parametrize("file, source, expected", CASES)
def test_misplaced(file: str, source: str, expected: list[str], tmp_path: Path) -> None:
    (tmp_path / file).parent.mkdir(parents=True)
    (tmp_path / file).write_text(source)
    assert misplaced([tmp_path / "dimos"]) == ({file: expected} if expected else {})


def test_the_list_of_exceptions_is_exact_both_ways() -> None:
    found = {"dimos/mapping/costmapper.py": ["a message"]}
    assert errors(found, {"dimos/mapping/costmapper.py"}) == []
    assert errors(found, set()) == ["a message"]
    assert errors({}, {"dimos/mapping/costmapper.py"}) == [
        "dimos/mapping/costmapper.py is in role_folders_exceptions.txt, but it defines nothing "
        "outside a role folder. Remove its line."
    ]


def test_role_folders() -> None:
    lines = EXCEPTIONS.read_text().splitlines()
    listed = {line for line in lines if line and not line.startswith("#")}
    problems = errors(misplaced(dimos_dirs()), listed)
    assert not problems, "\n".join(["", *problems, "See docs/development/packages.md."])
