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

from collections.abc import Callable
from pathlib import Path
from textwrap import dedent

import pytest

from dimos.codebase_checks.import_paths import module_name
from dimos.codebase_checks.package_boundaries import (
    WHITELIST,
    crossings,
    left_behind,
    owners,
    shared,
)
from dimos.codebase_checks.sources import old_place_files, python_files

MakeFiles = Callable[[dict[str, str]], list[tuple[Path, Path]]]

# A few packages for the checker's own tests, each with what its pyproject.toml requires.
# Robots reaches mapping and core only through navigation.
REQUIRES = {
    "dimos-core": ["numpy>=2"],
    "dimos-mapping": ["dimos-core==0.1.0"],
    "dimos-navigation": ["dimos-mapping==0.1.0; sys_platform == 'linux'"],
    "dimos-robots": ["dimos-navigation[bench]==0.1.0"],
}
# A file is named with its package first. Core has one folder inside the one of mapping.
EMPTY_MODULES = (
    "dimos-core/dimos/core/module.py",
    "dimos-core/dimos/mapping/models/grid.py",
    "dimos-mapping/dimos/mapping/voxels.py",
    "dimos-navigation/dimos/navigation/planner.py",
    "dimos-robots/dimos/robot/go2.py",
)
# The file to check, its source, and the imports the checker must report.
CASES = [
    pytest.param(
        "dimos-mapping/dimos/mapping/a.py",
        """
        import numpy
        import dimos.core.module
        import dimos.navigation.planner
        """,
        {"dimos.navigation.planner"},
        id="plain import",
    ),
    pytest.param(
        "dimos-mapping/dimos/mapping/a.py",
        """
        from dimos.core.module import Module
        from dimos.navigation.planner import plan
        """,
        {"dimos.navigation.planner"},
        id="from import of a name",
    ),
    pytest.param(
        "dimos-mapping/dimos/mapping/a.py",
        "from dimos.navigation import planner, missing",
        {"dimos.navigation.planner"},
        id="from import of a module",
    ),
    pytest.param(
        "dimos-mapping/dimos/mapping/a.py",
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
        "dimos-mapping/dimos/mapping/__init__.py",
        """
        from . import voxels
        from ..navigation import planner
        """,
        {"dimos.navigation.planner"},
        id="relative import in a package file",
    ),
    pytest.param(
        "dimos-mapping/dimos/mapping/a.py",
        "from dimos.mapping.models.grid import Grid",
        set(),
        id="import of a module that core owns inside mapping",
    ),
    pytest.param(
        "dimos-core/dimos/mapping/models/a.py",
        """
        from dimos.mapping.voxels import Voxel
        from . import grid
        """,
        {"dimos.mapping.voxels"},
        id="import from a module that core owns inside mapping",
    ),
    pytest.param(
        "dimos-core/dimos/core/a.py",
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
        "dimos-core/dimos/core/a.py",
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
        "dimos-robots/dimos/robot/a.py",
        """
        import dimos.navigation.planner
        import dimos.mapping.voxels
        import dimos.core.module
        """,
        set(),
        id="direct and transitive requirements",
    ),
    pytest.param(
        "dimos-navigation/dimos/navigation/a.py",
        "import dimos.robot.go2",
        {"dimos.robot.go2"},
        id="a requirement holds one way",
    ),
]


@pytest.fixture
def make_files(tmp_path: Path) -> MakeFiles:
    """Write sources into the folders of the few packages, as `python_files` returns them."""
    for package, lines in REQUIRES.items():
        folder = tmp_path / "packages" / package / "python"
        folder.mkdir(parents=True)
        (folder / "pyproject.toml").write_text(f"[project]\ndependencies = {lines}\n")

    def make(sources: dict[str, str]) -> list[tuple[Path, Path]]:
        files = []
        for file, text in sources.items():
            package, _, name = file.partition("/")
            path = tmp_path / "packages" / package / "python" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(dedent(text))
            files.append((path, Path(name)))
        return files

    return make


@pytest.mark.parametrize("file, source, expected", CASES)
def test_crossings(file: str, source: str, expected: set[str], make_files: MakeFiles) -> None:
    files = make_files({file: source, **dict.fromkeys(EMPTY_MODULES, "")})
    name = file.partition("/")[2]
    assert crossings(files) == {f"{name} -> {t}" for t in expected}


def test_shared(make_files: MakeFiles) -> None:
    files = make_files(
        {
            "dimos-mapping/dimos/mapping/contract.py": "import dimos.core.module",
            "dimos-mapping/dimos/mapping/grid.py": "import dimos.mapping.voxels",
            "dimos-mapping/dimos/mapping/voxels.py": "",
            "dimos-core/dimos/core/module.py": """
            def draw():
                import dimos.mapping.contract
            """,
            "dimos-navigation/dimos/navigation/planner.py": "import dimos.mapping.voxels",
            "dimos-robots/dimos/robot/go2.py": "import dimos.mapping.grid, dimos.mapping.voxels",
        }
    )
    assert shared(files, "dimos-mapping") == [
        "dimos.mapping.voxels (imports only core): dimos-navigation 1, dimos-robots 1",
        "dimos.mapping.contract (imports only core): dimos-core 1 as an option",
        "dimos.mapping.grid: dimos-robots 1",
    ]


def test_left_behind() -> None:
    assert left_behind([Path("dimos/core/sub/new.py")]) == [
        "dimos/core/sub/new.py: move it to packages/<package>/python/dimos/core/sub/new.py"
    ]


def test_files_sit_in_their_package() -> None:
    errors = left_behind(old_place_files())
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])


def test_package_boundaries() -> None:
    files = python_files()
    owner = owners(files)
    errors = []
    actual = crossings(files)
    whitelist = {
        line for line in WHITELIST.read_text().splitlines() if line and not line.startswith("#")
    }
    new = sorted(actual - whitelist)
    for line in new:
        path, target = line.split(" -> ")
        source = owner[module_name(Path(path))]
        errors.append(f"{line} ({source} does not require {owner[target]})")
    if new:
        errors.append(f"Only an optional import (rule 9) can be added to {WHITELIST.name}.")
    errors.extend(f"Stale whitelist entry: {line}" for line in sorted(whitelist - actual))
    assert not errors, "\n".join(["", *errors, "See docs/development/packages.md."])
