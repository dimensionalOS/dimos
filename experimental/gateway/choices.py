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

"""A blueprint's ChoiceAtoms as a uniform tree (JSON or YAML, choices.schema.json), and the graph some picks resolve to."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
import json
from pathlib import Path
import sys
from typing import Any

# how a choice shows: inferred from its options (display_for), annotations.yaml may say another
DISPLAYS = ("checkbox", "buttons", "dropdown")
# options that read as a yes/no switch
SWITCHES = ({"off", "on"}, {"false", "true"})
# up to this many options show side by side as buttons, more in a dropdown
MOST_BUTTONS = 4


class ChoicesError(ValueError):
    """A pick names no active choice, or an option the choice doesn't have, or a required choice is left out."""


def _kinds() -> tuple[Any, Any, Any]:
    # a checkout from before blueprint choices has Blueprint only
    from dimos.core.coordination import blueprints

    return (
        blueprints.Blueprint,
        getattr(blueprints, "ChoiceAtom", None),
        getattr(blueprints, "MetaBlueprint", None),
    )


def _module(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    from experimental.gateway.introspect import type_name

    cls = type_name(atom.module)
    return {
        "name": atom.name,
        "class": cls,
        "module": registry_names.get(cls, atom.module.__name__),
    }


def _registry_names() -> dict[str, str]:
    from dimos.robot.all_blueprints import all_modules

    return {path: name for name, path in all_modules.items()}


def _parts(
    fragment: Any, registry_names: Mapping[str, str]
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """A fragment's own modules (outside any choice) and its choices, in the order they're composed."""
    blueprint_kind, choice_kind, _ = _kinds()
    if isinstance(fragment, blueprint_kind):
        return [_module(atom, registry_names) for atom in fragment.blueprints], []
    if choice_kind is not None and isinstance(fragment, choice_kind):
        return [], [_choice(fragment, registry_names)]
    modules: list[dict[str, Any]] = []
    choices: list[dict[str, Any]] = []
    for child in fragment.blueprints:
        child_modules, child_choices = _parts(child, registry_names)
        modules += [module for module in child_modules if module not in modules]
        # one ChoiceAtom object composed twice is one choice
        choices += [choice for choice in child_choices if choice not in choices]
    return modules, choices


def display_for(values: list[str]) -> str:
    """checkbox for exactly off/on (or false/true), buttons for a few options, a dropdown for more."""
    if {value.lower() for value in values} in SWITCHES and len(values) == 2:
        return "checkbox"
    return "buttons" if len(values) <= MOST_BUTTONS else "dropdown"


def _choice(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    options = []
    for value, fragment in atom.choices.items():
        modules, choices = _parts(fragment, registry_names)
        options.append(
            {"value": value, "label": value, "description": None}
            | {"modules": modules, "choices": choices}
        )
    return {
        "id": atom.name,
        "label": atom.name,
        "description": None,
        "display": display_for(list(atom.choices)),
        "default": atom.default,
        "options": options,
    }


def every_atom(fragment: Any) -> Iterator[Any]:
    """Every BlueprintAtom in the fragment, under every option of every choice."""
    blueprint_kind, choice_kind, _ = _kinds()
    if isinstance(fragment, blueprint_kind):
        yield from fragment.blueprints
    elif choice_kind is not None and isinstance(fragment, choice_kind):
        for option in fragment.choices.values():
            yield from every_atom(option)
    else:
        for child in fragment.blueprints:
            yield from every_atom(child)


def describe(name: str, blueprint: Any) -> dict[str, Any]:
    """A blueprint as an option with no parent: its own modules and its choices."""
    modules, choices = _parts(blueprint, _registry_names())
    return {"name": name, "modules": modules, "choices": choices}


def every_choice(choices: list[dict[str, Any]]) -> Iterator[dict[str, Any]]:
    """Every choice in the tree, nested ones after the option that holds them."""
    for choice in choices:
        yield choice
        for option in choice["options"]:
            yield from every_choice(option["choices"])


def annotate(tree: dict[str, Any], notes: Mapping[str, Any] | None) -> list[str]:
    """Put annotations.yaml's labels, descriptions and display on the tree's choices; what names nothing is an error."""
    notes = notes or {}
    found = {choice["id"]: choice for choice in every_choice(tree["choices"])}
    errors = [
        f"{tree['name']}: annotations.yaml describes choice {choice_id!r}, which it doesn't have"
        for choice_id in notes
        if choice_id not in found
    ]
    for choice_id, note in notes.items():
        for choice in every_choice(tree["choices"]):
            if choice["id"] != choice_id:
                continue
            choice.update(
                {key: note[key] for key in ("label", "description", "display") if key in note}
            )
            options = {option["value"]: option for option in choice["options"]}
            for value, option_note in (note.get("options") or {}).items():
                if value not in options:
                    errors.append(
                        f"{tree['name']}: annotations.yaml describes option {value!r} of choice"
                        f" {choice_id!r}, which has only {', '.join(options)}"
                    )
                    continue
                options[value].update(
                    {
                        key: option_note[key]
                        for key in ("label", "description")
                        if key in option_note
                    }
                )
    return sorted(set(errors))


def active_picks(
    tree: dict[str, Any], picks: Mapping[str, str] | None = None, required: str = "error"
) -> dict[str, str]:
    """Each active choice's option under `picks` (else its default; a required one errors, or with required="first" takes its first)."""
    picks = dict(picks or {})
    active: dict[str, str] = {}

    def walk(choices: list[dict[str, Any]]) -> None:
        for choice in choices:
            values = [option["value"] for option in choice["options"]]
            value = picks.get(choice["id"], choice["default"])
            if value is None and required == "first":
                value = values[0]
            if value is None:
                raise ChoicesError(
                    f"choice {choice['id']!r} is required: pick one of {', '.join(values)}"
                )
            if value not in values:
                raise ChoicesError(
                    f"choice {choice['id']!r} has no option {value!r}: pick one of {', '.join(values)}"
                )
            active[choice["id"]] = value
            walk(choice["options"][values.index(value)]["choices"])

    walk(tree["choices"])
    unused = sorted(set(picks) - set(active))
    if unused:
        raise ChoicesError(f"no active choice named {', '.join(unused)}")
    return active


def resolve(blueprint: Any, picks: Mapping[str, str] | None = None) -> dict[str, Any]:
    """The concrete modules (with their streams' wires) under `picks`; a choice not picked takes its own default."""
    from dimos.core.coordination.blueprints import autoconnect
    from experimental.gateway.introspect import blueprint_modules

    composed: Any = autoconnect(blueprint)
    if hasattr(composed, "solidify"):
        solid = composed.solidify(choices=dict(picks or {}))
    elif picks:
        raise ChoicesError("this checkout's dimos has no blueprint choices")
    else:
        solid = composed
    return {"modules": blueprint_modules(solid, _registry_names())}


def _paths(choices: list[dict[str, Any]], above: dict[str, str]) -> Iterator[dict[str, str]]:
    """For each option in the tree, the picks that make it active (its choice and every choice above it)."""
    for choice in choices:
        for option in choice["options"]:
            picks = {**above, choice["id"]: option["value"]}
            yield picks
            yield from _paths(option["choices"], picks)


def adders(tree: dict[str, Any]) -> dict[str, list[dict[str, str]]]:
    """Each module instance's name, and the choice options that add it (none: the blueprint always runs it)."""
    found: dict[str, list[dict[str, str]]] = {module["name"]: [] for module in tree["modules"]}
    for choice in every_choice(tree["choices"]):
        for option in choice["options"]:
            for module in option["modules"]:
                found.setdefault(module["name"], []).append(
                    {"choice": choice["id"], "option": option["value"]}
                )
    return found


def super_graph(blueprint: Any, tree: dict[str, Any]) -> dict[str, Any]:
    """Every option's modules at once (renderable, not launchable), each with the options that add it."""
    always = {module["name"] for module in tree["modules"]}
    added_by = adders(tree)
    union: dict[str, dict[str, Any]] = {}
    # the defaults first, so a module several options configure shows as the defaults run it
    for picks in [{}, *_paths(tree["choices"], {})]:
        resolved = resolve(blueprint, active_picks(tree, picks, required="first"))
        for module in resolved["modules"]:
            union.setdefault(module["name"], module)
    modules = [
        {**module, "always": name in always, "added_by": added_by.get(name, [])}
        for name, module in union.items()
    ]
    return {"name": tree["name"], "all": True, "picks": None, "modules": modules}


def graph(
    blueprint: Any, tree: dict[str, Any], picks: Mapping[str, str] | None = None
) -> dict[str, Any]:
    """The graph `picks` resolve to, with every active choice's option said."""
    active = active_picks(tree, picks)
    return {"name": tree["name"], "all": False, "picks": active, **resolve(blueprint, active)}


def to_yaml(tree: dict[str, Any]) -> str:
    """The same tree as YAML, each repeated dict or list written once (an anchor, then aliases)."""
    import yaml

    seen: dict[str, Any] = {}

    def shared(value: Any) -> Any:
        if isinstance(value, dict):
            value = {key: shared(item) for key, item in value.items()}
        elif isinstance(value, list):
            value = [shared(item) for item in value]
        else:
            return value
        # empty ones stay inline: an alias would be longer than `[]`
        return seen.setdefault(json.dumps(value, sort_keys=True), value) if value else value

    class Dumper(yaml.SafeDumper):
        used: set[str] = set()

        def generate_anchor(self, node: Any) -> str:
            # anchors named after the module or option they stand for
            pairs = node.value if isinstance(node, yaml.MappingNode) else []
            names = [value.value for key, value in pairs if key.value in ("name", "value", "id")]
            names = names or ["shared"]
            anchor, number = str(names[0]), 1
            while anchor in self.used:
                number += 1
                anchor = f"{names[0]}{number}"
            self.used.add(anchor)
            return anchor

    return str(yaml.dump(shared(tree), Dumper=Dumper, sort_keys=False, width=120))


def labelled_tree(name: str) -> dict[str, Any]:
    """The tree GET /catalog/blueprints/{name}/choices serves, from this checkout."""
    from dimos.robot.get_all_blueprints import get_by_name
    from experimental.gateway import catalog

    tree = describe(name, get_by_name(name))
    tree, errors = catalog.labelled(tree, {}, catalog.choice_notes(Path.cwd(), name))
    if errors:
        raise ChoicesError("; ".join(errors))
    for choice in every_choice(tree["choices"]):
        for option in choice["options"]:
            del option["abilities"]
    return tree


if __name__ == "__main__":
    # python -m experimental.gateway.choices <blueprint> <out.json|out.yaml>: what .../choices serves
    found = labelled_tree(sys.argv[1])
    out = Path(sys.argv[2])
    out.write_text(to_yaml(found) if out.suffix == ".yaml" else json.dumps(found, indent=2) + "\n")
