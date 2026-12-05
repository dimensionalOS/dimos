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

"""Module bases that add their own section to a native module's launch line."""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Generic, TypeVar

from dimos.core.module import Module, ModuleConfig

_ModuleT = TypeVar("_ModuleT", bound=Module)


@dataclass(frozen=True)
class LaunchTrait(Generic[_ModuleT]):
    """A module base whose native process gets a launch section under ``name``."""

    # Listed in the launch's traits, which the Rust `#[module(traits(...))]` must match.
    name: str
    module: type[_ModuleT]
    # Its fields travel in the section, so they stay out of the native config.
    config: type[ModuleConfig]
    section: Callable[[_ModuleT], dict[str, Any]]


_LAUNCH_TRAITS: list[LaunchTrait[Any]] = []


def register_launch_trait(trait: LaunchTrait[_ModuleT]) -> None:
    _LAUNCH_TRAITS.append(trait)


def launch_traits_of(module: Module) -> list[LaunchTrait[Any]]:
    """The registered traits ``module`` has, in registration order."""
    return [trait for trait in _LAUNCH_TRAITS if isinstance(module, trait.module)]


def launch_trait_fields(config: ModuleConfig) -> set[str]:
    """The fields of ``config`` that belong to a registered trait."""
    return {
        field
        for trait in _LAUNCH_TRAITS
        if isinstance(config, trait.config)
        for field in trait.config.model_fields
    }
