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

"""The blueprints and modules of every dimos package that is here.

Each package lists its own in a generated file, `dimos/registry/<package>.py`. The folder
is listed and not looked up through entry points, so this also works when dimos runs from
a folder without being installed.
"""

import importlib
import pkgutil

from dimos.core.packages import REGISTRY


def _merge() -> tuple[dict[str, str], dict[str, str]]:
    blueprints: dict[str, str] = {}
    modules: dict[str, str] = {}
    for info in pkgutil.iter_modules(importlib.import_module(REGISTRY).__path__):
        registry = importlib.import_module(f"{REGISTRY}.{info.name}")
        blueprints.update(registry.all_blueprints)
        modules.update(registry.all_modules)
    return dict(sorted(blueprints.items())), dict(sorted(modules.items()))


all_blueprints, all_modules = _merge()
