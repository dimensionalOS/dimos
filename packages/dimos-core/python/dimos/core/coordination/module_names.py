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

"""The one rule for which running module a name names, shared by every lookup a client or coordinator makes."""

from __future__ import annotations

from collections.abc import Sequence
from typing import NamedTuple


class ModuleNames(NamedTuple):
    """What a running module can be named by; ``key`` is None from a coordinator too old to report it."""

    key: str | None
    address: str
    listed: str
    class_name: str


def select(name: str, modules: Sequence[ModuleNames], *, by_listed_name: bool = True) -> int:
    """The one running module ``name`` names: a key, else an address, else a listed name or class one module has."""
    # Restart and unload pass by_listed_name=False: a retry of a gone key is refused, never matched to another module.
    tiers = [
        [index for index, module in enumerate(modules) if module.key == name],
        [index for index, module in enumerate(modules) if module.address == name],
    ]
    if by_listed_name:
        tiers += [
            [index for index, module in enumerate(modules) if module.listed == name],
            [index for index, module in enumerate(modules) if module.class_name == name],
        ]
    for matches in tiers:
        if len(matches) > 1:
            named = ", ".join(sorted(_selecting_name(modules, index) for index in matches))
            raise ValueError(
                f"Multiple instances of {name!r} are deployed ({named}); use one of those names."
            )
        if matches:
            return matches[0]
    raise KeyError(name)


def selecting_names(modules: Sequence[ModuleNames]) -> list[str]:
    """A name for each module that names only it: its listed name when no other module shares it, else its key."""
    return [_selecting_name(modules, index) for index in range(len(modules))]


def _selecting_name(modules: Sequence[ModuleNames], index: int) -> str:
    module = modules[index]
    if sum(other.listed == module.listed for other in modules) == 1:
        return module.listed
    return module.key or module.address
