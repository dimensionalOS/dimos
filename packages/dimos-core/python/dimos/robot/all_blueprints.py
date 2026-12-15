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
import pkgutil

from dimos.core.packages import REGISTRY, installed_version, owner


class MixedVersionsError(RuntimeError):
    """Two dimos packages of this install have different versions."""


def _merge() -> tuple[dict[str, str], dict[str, str], dict[str, str]]:
    blueprints: dict[str, str] = {}
    modules: dict[str, str] = {}
    commands: dict[str, str] = {}
    core = owner(__name__)
    core_version = installed_version(core)
    for info in pkgutil.iter_modules(importlib.import_module(REGISTRY).__path__):
        name = f"{REGISTRY}.{info.name}"
        # The packages are released together and pin each other exactly, but pip only
        # warns when one of them is replaced by another version.
        package = owner(name)
        package_version = installed_version(package) if core_version else None
        if package_version and package_version != core_version:
            raise MixedVersionsError(
                f"{package} {package_version} does not match {core} {core_version}. "
                f"All dimos packages need the same version: "
                f"pip install {package}=={core_version}"
            )
        registry = importlib.import_module(name)
        blueprints.update(registry.all_blueprints)
        modules.update(registry.all_modules)
        commands.update(registry.all_commands)
    return (
        dict(sorted(blueprints.items())),
        dict(sorted(modules.items())),
        dict(sorted(commands.items())),
    )


all_blueprints, all_modules, all_commands = _merge()
