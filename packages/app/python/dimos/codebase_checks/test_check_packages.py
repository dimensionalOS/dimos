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

"""The rules of bin/check-packages. The `packages` job of CI runs the script itself."""

from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
import sys
import zipfile

import pytest

from dimos.constants import DIMOS_PROJECT_ROOT

_loader = SourceFileLoader("check_packages", str(DIMOS_PROJECT_ROOT / "bin" / "check-packages"))
_spec = spec_from_loader(_loader.name, _loader)
assert _spec is not None
check_packages = module_from_spec(_spec)
_loader.exec_module(check_packages)


@pytest.mark.parametrize(
    "wheels, expected",
    [
        pytest.param(
            {
                "dimos-core": {
                    "dimos/__init__.py",
                    "dimos/mapping/models.py",
                    "dimos_core-0.1.0.dist-info/licenses/LICENSE.md",
                },
                "dimos-mapping": {"dimos/mapping/occupancy.py"},
            },
            [],
            id="two wheels that share a folder and no file",
        ),
        pytest.param(
            {
                "dimos-core": {"dimos/mapping/models.py"},
                "dimos-mapping": {"dimos/mapping/models.py"},
            },
            ["dimos/mapping/models.py: in dimos-core and in dimos-mapping"],
            id="a path in two wheels",
        ),
        pytest.param(
            {"dimos-mapping": {"dimos/__init__.py"}},
            [
                "dimos-mapping: dimos/__init__.py: the only __init__.py is dimos/__init__.py of dimos-core"
            ],
            id="dimos/__init__.py outside core",
        ),
        pytest.param(
            {"dimos-core": {"dimos/__init__.py", "dimos/core/__init__.py"}},
            [
                "dimos-core: dimos/core/__init__.py: the only __init__.py is dimos/__init__.py of dimos-core"
            ],
            id="a second __init__.py",
        ),
        pytest.param(
            {
                "dimos-core": {
                    "dimos/core/test_module.py",
                    "dimos/core/conftest.py",
                    "dimos/agents/fixtures/reply.json",
                    "dimos/core/testing.py",
                }
            },
            [
                "dimos-core: dimos/agents/fixtures/reply.json: a test file",
                "dimos-core: dimos/core/conftest.py: a test file",
                "dimos-core: dimos/core/test_module.py: a test file",
            ],
            id="test files",
        ),
        pytest.param(
            {
                "dimos-agents": {
                    "dimos/agents/harness/skills/real2sim/SKILL.md",
                    "dimos/agents/harness/skills/real2sim/README.md",
                    "dimos/agents/harness/SKILL.md",
                },
                "dimos-simulation": {"dimos/agents/harness/skills/other/SKILL.md"},
            },
            [
                "dimos-agents: dimos/agents/harness/SKILL.md: a message definition, a crate or a docs page",
                "dimos-agents: dimos/agents/harness/skills/real2sim/README.md: a message definition, a crate or a docs page",
                "dimos-simulation: dimos/agents/harness/skills/other/SKILL.md: a message definition, a crate or a docs page",
            ],
            id="only agent harness skill instructions are runtime Markdown",
        ),
        pytest.param(
            {
                "dimos-core": {
                    "msgs/geometry_msgs/Vector3.lcm",
                    "dimos/memory/intro.md",
                    "dimos/recorder/Cargo.toml",
                    "dimos/recorder/src/lib.rs",
                }
            },
            [
                "dimos-core: dimos/memory/intro.md: a message definition, a crate or a docs page",
                "dimos-core: dimos/recorder/Cargo.toml: a message definition, a crate or a docs page",
                "dimos-core: dimos/recorder/src/lib.rs: a message definition, a crate or a docs page",
                "dimos-core: msgs/geometry_msgs/Vector3.lcm: a message definition, a crate or a docs page",
            ],
            id="what sits next to python/",
        ),
    ],
)
def test_file_errors(wheels, expected):
    assert check_packages.file_errors(wheels) == expected


@pytest.mark.parametrize(
    "sizes, expected",
    [
        pytest.param({"dimos_web-0.1.0/web/relay/main.ts": 9_000}, [], id="a small sdist"),
        pytest.param(
            {
                "dimos_web-0.1.0/web/node_modules/vite/index.js": 9_000,
                "dimos_web-0.1.0/web/cockpit/node_modules/react/index.js": 9_000,
            },
            [
                "2 files below node_modules, such as dimos_web-0.1.0/web/cockpit/node_modules/react/index.js"
            ],
            id="packages that npm downloaded",
        ),
        pytest.param(
            {
                "dimos_agents-0.1.0/dimos/agents/agent.py": 9_000,
                "dimos_agents-0.1.0/dimos/agents/mcp/fixtures/test_prompt.json": 9_000,
                "dimos_agents-0.1.0/dimos/agents/fixtures/test_where_am_i.json": 9_000,
            },
            [
                "2 files of test data, such as dimos_agents-0.1.0/dimos/agents/fixtures/test_where_am_i.json"
            ],
            id="recordings of the tests",
        ),
        pytest.param(
            {"dimos_core-0.1.0/target/debug/recorder": 50_000_000},
            ["50 MB unpacked, more than 40 MB"],
            id="the output of a build",
        ),
    ],
)
def test_sdist_errors(sizes, expected):
    assert check_packages.sdist_errors(sizes) == expected


REQUIRES = {"dimos-core": set(), "dimos-mapping": {"dimos-core"}, "dimos-web": {"dimos-core"}}


@pytest.mark.parametrize(
    "previous, wheels, expected",
    [
        pytest.param(
            {"dimos-core": ["dimos/mapping/models.py"]},
            {"dimos-core": set(), "dimos-mapping": {"dimos/mapping/models.py"}},
            [],
            id="up, to a package that requires the old owner",
        ),
        pytest.param(
            {"dimos-mapping": ["dimos/mapping/models.py"]},
            {"dimos-core": {"dimos/mapping/models.py"}, "dimos-mapping": set()},
            [
                "dimos/mapping/models.py: moved from dimos-mapping to dimos-core, which does not require it"
            ],
            id="down, to a dependency",
        ),
        pytest.param(
            {"dimos-mapping": ["dimos/mapping/server.py"]},
            {"dimos-mapping": set(), "dimos-web": {"dimos/mapping/server.py"}},
            [
                "dimos/mapping/server.py: moved from dimos-mapping to dimos-web, which does not require it"
            ],
            id="sideways",
        ),
        pytest.param(
            {"dimos-mapping": ["dimos/mapping/models.py", "dimos/mapping/old.py"]},
            {"dimos-mapping": {"dimos/mapping/models.py"}},
            [],
            id="a file that stays and a file that is gone",
        ),
        pytest.param(
            {"dimos-old": ["dimos/old/thing.py"]},
            {"dimos-core": {"dimos/old/thing.py"}},
            ["dimos/old/thing.py: moved from dimos-old to dimos-core, which does not require it"],
            id="from a package that is no longer built",
        ),
        pytest.param({}, {"dimos-core": {"dimos/__init__.py"}}, [], id="no earlier release"),
    ],
)
def test_moved_file_errors(previous, wheels, expected):
    assert check_packages.moved_file_errors(previous, wheels, REQUIRES) == expected


@pytest.mark.parametrize(
    "failures, optional, expected",
    [
        pytest.param({}, {}, [], id="every module imports"),
        pytest.param(
            {"dimos.dds": "misses cyclonedds"},
            {"dimos.dds": "cyclonedds"},
            [],
            id="an optional module misses what the list says",
        ),
        pytest.param(
            {"dimos.dds": "misses cyclonedds"},
            {},
            ["dimos.dds: misses cyclonedds"],
            id="a module that needs an extra and is not on the list",
        ),
        pytest.param(
            {"dimos.dds": "misses aiortc"},
            {"dimos.dds": "cyclonedds"},
            ["dimos.dds: misses aiortc"],
            id="an optional module misses something else",
        ),
        pytest.param(
            {"dimos.theme": "misses None"},
            {},
            ["dimos.theme: misses None"],
            id="a module that is not on the list and misses a module without a name",
        ),
        pytest.param(
            {"dimos.theme": "FileNotFoundError: dimos.tcss"},
            {},
            ["dimos.theme: FileNotFoundError: dimos.tcss"],
            id="another error",
        ),
        pytest.param(
            {},
            {"dimos.dds": "cyclonedds"},
            ["dimos.dds: on the list of optional modules, but it imports"],
            id="a listed module that imports",
        ),
        pytest.param(
            {},
            {"dimos.gone": "cyclonedds"},
            ["dimos.gone: on the list of optional modules, but it is not in the wheel"],
            id="a listed module that the wheel does not hold",
        ),
    ],
)
def test_import_errors(failures, optional, expected):
    modules = {"dimos.dds", "dimos.theme"}
    assert check_packages.import_errors(failures, modules, optional) == expected


def test_import_failure_names_the_library(tmp_path):
    work, system = tmp_path / "work", tmp_path / "system"
    work.mkdir()
    system.mkdir()
    (system / "of_the_system.py").touch()
    (work / "reaches_out.py").write_text(
        f"import sys\nsys.path.insert(0, {str(system)!r})\nimport of_the_system"
    )
    (work / "missing.py").write_text("import not_installed")
    (work / "fine.py").touch()

    def failure(module: str) -> str:
        return check_packages.import_failure(Path(sys.executable), module, work, {})

    assert failure("fine") == ""
    assert failure("missing") == "misses not_installed"
    # What a module finds outside the environment is missing too, as gi from the system.
    assert failure("reaches_out") == "misses of_the_system"


def test_modules_of():
    files = {"dimos/__init__.py", "dimos/core/module.py", "dimos/cli/dimos.tcss"}
    assert check_packages.modules_of(files) == {"dimos", "dimos.core.module"}


def test_lfs_pointers(tmp_path):
    pointer = "version https://git-lfs.github.com/spec/v1\noid sha256:40db\nsize 1218198\n"
    wheel = tmp_path / "dimos_robots-0.1.0-py3-none-any.whl"
    with zipfile.ZipFile(wheel, "w") as archive:
        archive.writestr("dimos/robot/m20/assets/meshes/knee.usdc", pointer)
        archive.writestr("dimos/robot/m20/assets/meshes/wheel.usdc", b"PXR-USDC" + bytes(2000))
        archive.writestr("dimos/robot/m20/assets/m20.usda", "#usda 1.0\n")

    assert check_packages.lfs_pointers(wheel) == ["dimos/robot/m20/assets/meshes/knee.usdc"]


def test_required_siblings(tmp_path):
    def wheel(package: str, *requirements: str) -> Path:
        path = tmp_path / f"{package}.whl"
        lines = [f"Name: {package}", *(f"Requires-Dist: {line}" for line in requirements)]
        with zipfile.ZipFile(path, "w") as archive:
            archive.writestr(f"{package}-0.1.0.dist-info/METADATA", "\n".join(lines) + "\n\nText\n")
        return path

    wheels = {
        "dimos-core": wheel("dimos-core", "numpy>=1.26.4", "cyclonedds>=11.1.0; extra == 'dds'"),
        "dimos-mapping": wheel("dimos-mapping", "dimos_core==0.1.0", "numba>=0.60.0"),
        "dimos-navigation": wheel("dimos-navigation", "Dimos-Mapping==0.1.0"),
        "dimos-web": wheel(
            "dimos-web",
            "dimos-core==0.1.0",
            "dimos-mapping==0.1.0; sys_platform == 'darwin'",
            "dimos-navigation==0.1.0; extra == 'navigation'",
        ),
    }

    assert check_packages.required_siblings(wheels) == {
        "dimos-core": set(),
        "dimos-mapping": {"dimos-core"},
        "dimos-navigation": {"dimos-mapping", "dimos-core"},
        "dimos-web": {"dimos-core"},
    }
