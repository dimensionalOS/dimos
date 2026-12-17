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

"""A robot package requires what its default blueprints need.

The boundary check lets a robot import any package as an option. It does not tell whether a
default blueprint needs such an import. This test does: it loads them without the packages
that the robot does not require, as after `pip install dimos-unitree`.
"""

from importlib.util import find_spec
import subprocess
import sys

import pytest

from dimos.robot.all_blueprints import all_blueprints

_LOAD = """
import importlib
import sys

from dimos.codebase_checks.import_paths import module_name
from dimos.codebase_checks.package_boundaries import required_packages
from dimos.codebase_checks.sources import python_files
from dimos.core.global_config import global_config
from dimos.core.packages import owner

package, *blueprints = sys.argv[1:]
installed = required_packages(package)
for _, path in python_files():
    module = module_name(path)
    if owner(module) not in installed:
        # Now an import of it fails, as for a missing package.
        sys.modules[module] = None
# The real robot without a viewer, also when the environment of the developer says otherwise.
global_config.update(viewer="none", simulation="", replay=False)
for module in blueprints:
    importlib.import_module(module)
"""


@pytest.mark.parametrize(
    "package, names",
    [
        ("dimos-drone", ["drone-basic"]),
        (
            "dimos-unitree",
            ["unitree-go2-basic", "unitree-go2", "unitree-go2-joystick-record"],
        ),
        pytest.param(
            "dimos-unitree",
            ["unitree-g1"],
            marks=pytest.mark.skipif(
                find_spec("unitree_sdk2py") is None, reason="the unitree-dds extra is not installed"
            ),
        ),
        ("dimos-arms", ["coordinator-openyam", "openyam-planner-coordinator"]),
        # The models of these arms are large datasets.
        pytest.param(
            "dimos-arms",
            [
                "coordinator-cartesian-ik-mock",
                "coordinator-cartesian-ik-piper",
                "coordinator-mock",
                "coordinator-piper",
                "coordinator-teleop-xarm7",
                "coordinator-velocity-xarm6",
                "coordinator-xarm7",
                "piper-teleop",
                "xarm7-teleop",
            ],
            marks=pytest.mark.self_hosted,
        ),
        ("dimos-robots", ["alfred-nav", "m20", "r1pro-coordinator"]),
    ],
)
def test_default_blueprints_load_with_what_the_package_requires(
    package: str, names: list[str]
) -> None:
    modules = [all_blueprints[name].split(":")[0] for name in names]
    result = subprocess.run(
        [sys.executable, "-c", _LOAD, package, *modules], capture_output=True, text=True
    )
    assert result.returncode == 0, result.stderr
