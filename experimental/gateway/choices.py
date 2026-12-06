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

"""A blueprint's ChoiceAtoms as JSON: the choice tree, its defaults, and the module graph a set of picks resolves to."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any


def _module(atom: Any) -> dict[str, Any]:
    from experimental.gateway.introspect import type_name

    return {"name": atom.name, "class": type_name(atom.module)}


def _parts(fragment: Any) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """A fragment's own modules (outside any choice) and its choices, in the order they're composed."""
    from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom

    if isinstance(fragment, Blueprint):
        return [_module(atom) for atom in fragment.blueprints], []
    if isinstance(fragment, ChoiceAtom):
        return [], [choice_tree(fragment)]
    modules: list[dict[str, Any]] = []
    choices: list[dict[str, Any]] = []
    for child in fragment.blueprints:
        child_modules, child_choices = _parts(child)
        modules += [module for module in child_modules if module not in modules]
        choices += child_choices
    return modules, choices


def choice_tree(atom: Any) -> dict[str, Any]:
    options = []
    for value, fragment in atom.choices.items():
        modules, choices = _parts(fragment)
        options.append({"value": value, "label": value, "modules": modules, "choices": choices})
    return {"id": atom.name, "label": atom.name, "default": atom.default, "options": options}


def defaults(choices: list[dict[str, Any]]) -> dict[str, str]:
    """Each choice's default, and its default option's nested choices' defaults (only the active ones)."""
    picked: dict[str, str] = {}
    for choice in choices:
        if choice["default"] is None:
            continue
        picked[choice["id"]] = choice["default"]
        option = next(
            option for option in choice["options"] if option["value"] == choice["default"]
        )
        picked.update(defaults(option["choices"]))
    return picked


def graph(blueprint: Any, picks: Mapping[str, str] | None = None) -> dict[str, Any]:
    """The concrete modules (with their streams' wires) a MetaBlueprint solidifies to under `picks`."""
    from dimos.robot.all_blueprints import all_modules
    from experimental.gateway.introspect import blueprint_modules

    solid = blueprint.solidify(choices=dict(picks or {}))
    return {"modules": blueprint_modules(solid, {path: name for name, path in all_modules.items()})}


def describe(name: str, blueprint: Any) -> dict[str, Any]:
    """The whole JSON form: always-on modules, the choice tree, the defaults, and the default graph."""
    modules, choices = _parts(blueprint)
    picked = defaults(choices)
    return {
        "blueprint": name,
        "modules": modules,
        "choices": choices,
        "defaults": picked,
        "graph": {"choices": picked, **graph(blueprint, picked)},
    }
