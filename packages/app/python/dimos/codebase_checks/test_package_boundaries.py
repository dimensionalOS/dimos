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

from collections.abc import Callable
from pathlib import Path
from textwrap import dedent

import pytest

from dimos.codebase_checks import package_boundaries
from dimos.codebase_checks.import_paths import module_name
from dimos.codebase_checks.package_boundaries import (
    WHITELIST,
    crossings,
    left_behind,
    misplaced,
    shared,
)
from dimos.codebase_checks.sources import old_place_files, python_files
from dimos.core import packages
from dimos.core.packages import owner

MakeFiles = Callable[[dict[str, str]], list[tuple[Path, Path]]]

# A small map for the checker's own tests. Core owns one folder inside mapping, and
# robots reaches mapping and core only through navigation.
OWNERS = {
    "dimos.core": "core",
    "dimos.mapping": "mapping",
    "dimos.mapping.models": "core",
    "dimos.navigation": "navigation",
    "dimos.robot": "robots",
}
REQUIRES: dict[str, tuple[str, ...]] = {
    "core": (),
    "mapping": ("core",),
    "navigation": ("mapping",),
    "robots": ("navigation",),
}
EMPTY_MODULES = (
    "dimos/core/module.py",
    "dimos/mapping/models/grid.py",
    "dimos/mapping/voxels.py",
    "dimos/navigation/planner.py",
    "dimos/robot/go2.py",
)
# The file to check, its source, and the imports the checker must report.
CASES = [
    pytest.param(
        "dimos/mapping/a.py",
        """
        import numpy
        import dimos.core.module
        import dimos.navigation.planner
        """,
        {"dimos.navigation.planner"},
        id="plain import",
    ),
    pytest.param(
        "dimos/mapping/a.py",
        """
        from dimos.core.module import Module
        from dimos.navigation.planner import plan
        """,
        {"dimos.navigation.planner"},
        id="from import of a name",
    ),
    pytest.param(
        "dimos/mapping/a.py",
        "from dimos.navigation import planner, missing",
        {"dimos.navigation.planner", "dimos.navigation"},
        id="from import of a module",
    ),
    pytest.param(
        "dimos/mapping/a.py",
        """
        from . import voxels
        from .voxels import Voxel
        from ..navigation import planner
        from ..robot.go2 import Go2
        """,
        {"dimos.navigation.planner", "dimos.robot.go2"},
        id="relative import",
    ),
    pytest.param(
        "dimos/mapping/__init__.py",
        """
        from . import voxels
        from .. import navigation
        """,
        {"dimos.navigation"},
        id="relative import in a package file",
    ),
    pytest.param(
        "dimos/mapping/a.py",
        "from dimos.mapping.models.grid import Grid",
        set(),
        id="import of a module that core owns inside mapping",
    ),
    pytest.param(
        "dimos/mapping/models/a.py",
        """
        from dimos.mapping.voxels import Voxel
        from . import grid
        import dimos.mapping.models_old
        """,
        {"dimos.mapping.voxels", "dimos.mapping.models_old"},
        id="import from a module that core owns inside mapping",
    ),
    pytest.param(
        "dimos/core/a.py",
        """
        def load():
            import dimos.mapping.voxels

        class Loader:
            def load(self):
                try:
                    import dimos.core.module
                except ImportError:
                    import dimos.navigation.planner
        """,
        {"dimos.mapping.voxels", "dimos.navigation.planner"},
        id="import inside a function",
    ),
    pytest.param(
        "dimos/core/a.py",
        """
        import typing
        from typing import TYPE_CHECKING

        if TYPE_CHECKING:
            import dimos.mapping.voxels
        else:
            import dimos.navigation.planner
        if typing.TYPE_CHECKING:
            import dimos.robot.go2
        """,
        {"dimos.navigation.planner"},
        id="TYPE_CHECKING guard",
    ),
    pytest.param(
        "dimos/robot/a.py",
        """
        import dimos.navigation.planner
        import dimos.mapping.voxels
        import dimos.core.module
        """,
        set(),
        id="direct and transitive requirements",
    ),
    pytest.param(
        "dimos/navigation/a.py",
        "import dimos.robot.go2",
        {"dimos.robot.go2"},
        id="a requirement holds one way",
    ),
]


@pytest.fixture
def make_files(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> MakeFiles:
    """Write sources to check against the small map. They come as `python_files` returns them."""
    monkeypatch.setattr(packages, "MODULE_OWNERS", OWNERS)
    monkeypatch.setattr(package_boundaries, "REQUIRES", REQUIRES)

    def make(sources: dict[str, str]) -> list[tuple[Path, Path]]:
        for file, text in sources.items():
            (tmp_path / file).parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / file).write_text(dedent(text))
        return [(tmp_path / file, Path(file)) for file in sources]

    return make


@pytest.mark.parametrize("name, source, expected", CASES)
def test_crossings(name: str, source: str, expected: set[str], make_files: MakeFiles) -> None:
    files = make_files({name: source, **dict.fromkeys(EMPTY_MODULES, "")})
    assert crossings(files) == {f"{name} -> {t}" for t in expected}


def test_shared(make_files: MakeFiles) -> None:
    files = make_files(
        {
            "dimos/mapping/contract.py": "import dimos.core.module",
            "dimos/mapping/grid.py": "import dimos.mapping.voxels",
            "dimos/mapping/voxels.py": "",
            "dimos/core/module.py": """
            def draw():
                import dimos.mapping.contract
            """,
            "dimos/navigation/planner.py": "import dimos.mapping.voxels",
            "dimos/robot/go2.py": "import dimos.mapping.grid, dimos.mapping.voxels",
        }
    )
    assert shared(files, "mapping") == [
        "dimos.mapping.voxels (imports only core): navigation 1, robots 1",
        "dimos.mapping.contract (imports only core): core 1 as an option",
        "dimos.mapping.grid: robots 1",
    ]


@pytest.mark.parametrize(
    "files, expected",
    [
        pytest.param(
            ["packages/core/python/dimos/core/module.py"],
            [],
            id="a file in its package",
        ),
        pytest.param(
            ["packages/core/python/dimos/mapping/models/grid.py"],
            [],
            id="a file that the map takes out of its folder",
        ),
        pytest.param(
            ["packages/core/python/dimos/mapping/voxels.py"],
            ["packages/core/python/dimos/mapping/voxels.py: the map gives it to mapping"],
            id="a file in the member of another package",
        ),
    ],
)
def test_misplaced(
    files: list[str], expected: list[str], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(packages, "MODULE_OWNERS", OWNERS)
    # A member's files are imported from the path below packages/<package>/python.
    sources = [(tmp_path / file, Path(*Path(file).parts[3:])) for file in files]
    assert misplaced(sources, tmp_path) == expected


@pytest.mark.parametrize(
    "file, expected",
    [
        pytest.param(
            "dimos/core/sub/new.py",
            "dimos/core/sub/new.py: move it to packages/core/python/dimos/core/sub/new.py",
            id="a Python file",
        ),
        pytest.param(
            "dimos/mapping/models/grid.yaml",
            "dimos/mapping/models/grid.yaml: move it to "
            "packages/core/python/dimos/mapping/models/grid.yaml",
            id="a data file",
        ),
        pytest.param(
            "dimos/lights/blink.py",
            "dimos/lights/blink.py: move it to a package",
            id="a folder that no package owns",
        ),
    ],
)
def test_left_behind(file: str, expected: str, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(packages, "MODULE_OWNERS", OWNERS)
    assert left_behind([Path(file)]) == [expected]


def test_files_sit_in_their_package() -> None:
    errors = misplaced(python_files()) + left_behind(old_place_files())
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])


def test_package_boundaries() -> None:
    files = python_files()
    errors = [f"No package owns {name}" for _, name in files if owner(module_name(name)) is None]
    actual = crossings(files)
    whitelist = {
        line for line in WHITELIST.read_text().splitlines() if line and not line.startswith("#")
    }
    new = sorted(actual - whitelist)
    for line in new:
        path, target = line.split(" -> ")
        source = owner(module_name(Path(path)))
        errors.append(f"{line} ({source} does not require {owner(target)})")
    if new:
        errors.append(f"Only an optional import (rule 9) can be added to {WHITELIST.name}.")
    errors.extend(f"Stale whitelist entry: {line}" for line in sorted(whitelist - actual))
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])
