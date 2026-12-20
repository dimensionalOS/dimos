# Copyright 2025-2026 Dimensional Inc.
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

"""The blueprints, modules and CLI commands of every dimos package that is here.

Each package lists its own in a generated file, `dimos/registry/<package>.py`. The folder
is listed and not looked up through entry points, so this also works when dimos runs from
a folder without being installed.
"""

import importlib
from importlib.metadata import PackageNotFoundError, distribution
import pkgutil
import re

from dimos.core.packages import CORE, REGISTRY, installed_version

# A requirement such as `dimos-astar==0.1.0` or `dimos-core[dds]==0.1.0 ; extra == "dds"`.
PIN = re.compile(r"(dimos-[\w.-]+?)\s*(?:\[[^]]*\])?\s*==\s*([^\s;,]+)")


class MixedVersionsError(RuntimeError):
    """Two dimos packages of this install have different versions."""


def _released_together(packages: list[str]) -> set[str]:
    """The packages, and the dimos packages that they pin to their own version.

    That is how a package requires another one of its release. It finds a package without
    a registry file, as dimos-astar is, and leaves out a library with a version of its own.
    """
    names = set(packages)
    for package in packages:
        try:
            installed = distribution(package)
        except PackageNotFoundError:
            continue
        for line in installed.requires or []:
            pin = PIN.match(line)
            if pin and pin[2] == installed.version:
                names.add(pin[1])
    return names


def _refuse_mixed_versions(packages: list[str]) -> None:
    """Stop when an installed dimos package has another version than core.

    The packages are released together and pin each other exactly, but pip only warns when
    one of them is replaced by another version.
    """
    core_version = installed_version(CORE)
    if core_version is None:
        return
    for package in sorted(_released_together(packages)):
        package_version = installed_version(package)
        if package_version and package_version != core_version:
            raise MixedVersionsError(
                f"{package} {package_version} does not match {CORE} {core_version}. "
                f"All dimos packages need the same version: "
                f"pip install {package}=={core_version}"
            )


def _merge() -> tuple[dict[str, str], dict[str, str], dict[str, str], dict[str, str]]:
    names = [info.name for info in pkgutil.iter_modules(importlib.import_module(REGISTRY).__path__)]
    # Only a name with dimos- is published. The application has none and is never installed.
    _refuse_mixed_versions([f"dimos-{name}" for name in names])
    blueprints: dict[str, str] = {}
    modules: dict[str, str] = {}
    commands: dict[str, str] = {}
    optional: dict[str, str] = {}
    for name in names:
        registry = importlib.import_module(f"{REGISTRY}.{name}")
        blueprints.update(registry.all_blueprints)
        modules.update(registry.all_modules)
        commands.update(registry.all_commands)
        optional.update(registry.optional_imports)
    return (
        dict(sorted(blueprints.items())),
        dict(sorted(modules.items())),
        dict(sorted(commands.items())),
        dict(sorted(optional.items())),
    )


all_blueprints, all_modules, all_commands, optional_imports = _merge()
