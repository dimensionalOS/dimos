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

"""A blueprint's ChoiceAtoms as a uniform tree (responses.Choice), and the graph some picks resolve to."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from typing import Any

from dimos.utils.logging_config import setup_logger
from experimental.gateway import constants

logger = setup_logger()


class ChoicesError(ValueError):
    """A pick names no active choice, or an option the choice doesn't have, or a required choice is left out."""


def _kinds() -> tuple[Any, Any]:
    # a checkout from before blueprint choices has Blueprint only
    from dimos.core.coordination import blueprints

    return (
        blueprints.Blueprint,
        getattr(blueprints, "ChoiceAtom", None),
    )


def _module(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    from experimental.gateway.introspect import type_name

    cls = type_name(atom.module)
    return {
        "name": atom.name,
        "class": cls,
        "module": registry_names.get(cls, atom.module.__name__),
    }


def _module_detail(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    """A module with its streams and the config the blueprint gives it."""
    from experimental.gateway.introspect import type_name

    return _module(atom, registry_names) | {
        "streams": [
            {"name": stream.name, "type": type_name(stream.type), "direction": stream.direction}
            for stream in atom.streams
        ],
        "config": _shown(atom.kwargs),
    }


def _shown(values: Mapping[str, Any]) -> dict[str, Any]:
    """Values the blueprint sets, as JSON, a secret one as •••."""
    from experimental.gateway.introspect import (
        catalog_value,
        is_secret_name,
        jsonable,
        secret_value,
    )

    return {
        key: constants.HIDDEN
        if is_secret_name(key) or secret_value(value)
        else jsonable(catalog_value(value)[0])
        for key, value in values.items()
    }


def _registry_names() -> dict[str, str]:
    from dimos.robot.all_blueprints import all_modules

    return {path: name for name, path in all_modules.items()}


def _parts(
    fragment: Any, registry_names: Mapping[str, str]
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """A fragment's own modules (outside any choice) and its choices, in the order they're composed."""
    blueprint_kind, choice_kind = _kinds()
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
    lowered = {value.lower() for value in values}
    if any(lowered == pair and len(values) == len(pair) for pair in constants.SWITCHES):
        return "checkbox"
    return "buttons" if len(values) <= constants.MOST_BUTTONS else "dropdown"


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


def _transport_entries(transport_map: Mapping[Any, Any]) -> list[dict[str, Any]]:
    """Pinned transports: the topic the graph shows, and the topic string .namespace() moves (null: it can't)."""
    from dimos.core.stream import TransportSpec
    from dimos.core.transport import PubSubTransport
    from experimental.gateway.introspect import spec_topic, type_name

    entries = []
    for (name, kind), spec in transport_map.items():
        raw = None
        if isinstance(spec, TransportSpec) and spec.args and isinstance(spec.args[0], str):
            raw = spec.args[0]
        elif isinstance(spec, PubSubTransport):
            encoded = spec.cbor_encode().get("topic")
            raw = encoded if isinstance(encoded, str) else None
        topic = spec_topic(spec)
        # the topic must follow from the moved string, or a namespaced copy would read wrong
        if raw is not None and topic != "/" + raw.removeprefix("dimos/").lstrip("/"):
            raw = None
        entries.append({"name": name, "type": type_name(kind), "topic": topic, "raw": raw})
    return entries


def _remap_entries(remappings: Any) -> list[dict[str, Any]]:
    from experimental.gateway.introspect import type_name

    return [
        {
            "module": {"instance": module}
            if isinstance(module, str)
            else {"class": type_name(module), "name": module.name},
            "stream": old,
            # a module-ref remapping (a class or Spec) wires no stream
            "to": new if isinstance(new, str) else None,
        }
        for module, old, new in remappings
    ]


def _operation(operation: Any) -> dict[str, Any] | None:
    """A deferred MetaBlueprint call that changes the graph or its config, as data; None for the rest (hosts, checks)."""
    from experimental.gateway.introspect import type_name

    # by name: a run's checkout may be an older dimos, without some of these
    method, args, kwargs = operation.method.__name__, operation.args, operation.kwargs
    if method == "remappings":
        return {"op": "remappings", "entries": _remap_entries(args[0])}
    if method == "transports":
        return {"op": "transports", "entries": _transport_entries(args[0])}
    if method == "disabled_modules":
        return {"op": "disabled_modules", "classes": [type_name(module) for module in args]}
    if method == "global_config":
        return {"op": "global_config", "values": _shown(kwargs)}
    if method == "namespace":
        return {
            "op": "namespace",
            "prefix": args[0],
            "shared": list(kwargs.get("shared", ())),
            "share_tf": kwargs.get("share_tf", True),
        }
    return None


def composition(fragment: Any, registry_names: Mapping[str, str] | None = None) -> dict[str, Any]:
    """A blueprint before any choice is applied, as data a client resolves itself (dimos-react's resolveBlueprint)."""
    from experimental.gateway.introspect import type_name

    registry_names = _registry_names() if registry_names is None else registry_names
    blueprint_kind, choice_kind = _kinds()
    if isinstance(fragment, blueprint_kind):
        return {
            "kind": "blueprint",
            "modules": [_module_detail(atom, registry_names) for atom in fragment.blueprints],
            "disabled": [type_name(module) for module in fragment.disabled_modules_tuple],
            "remappings": [
                {"instance": instance, "stream": old, "to": new if isinstance(new, str) else None}
                for (instance, old), new in fragment.remapping_map.items()
            ],
            "transports": _transport_entries(fragment.transport_map),
            "global_config": _shown(fragment.global_config_overrides),
        }
    if choice_kind is not None and isinstance(fragment, choice_kind):
        return {
            "kind": "choice",
            "id": fragment.name,
            "default": fragment.default,
            "options": [
                {"value": value, "fragment": composition(option, registry_names)}
                for value, option in fragment.choices.items()
            ],
        }
    operations = [_operation(each) for each in getattr(fragment, "_operations", ())]
    return {
        "kind": "meta",
        "parts": [composition(child, registry_names) for child in fragment.blueprints],
        "operations": [each for each in operations if each is not None],
    }


def every_pick_set(tree: dict[str, Any], most: int) -> list[dict[str, str]]:
    """Up to `most` distinct pick sets, the defaults first, then one option changed at a time from those found."""
    required = {
        choice["id"]: choice["options"][0]["value"]
        for choice in every_choice(tree["choices"])
        if choice["default"] is None
    }

    def active(picks: dict[str, str]) -> dict[str, str] | None:
        # a pick under an option no longer picked is dropped, not refused
        reached: dict[str, str] = {}

        def walk(choices: list[dict[str, Any]]) -> None:
            for choice in choices:
                value = picks.get(choice["id"], choice["default"])
                option = next((each for each in choice["options"] if each["value"] == value), None)
                if value is not None and option is not None:
                    reached[choice["id"]] = value
                    walk(option["choices"])

        walk(tree["choices"])
        try:
            return active_picks(tree, reached)
        except ChoicesError:
            return None

    start = active(required)
    found = [] if start is None else [start]
    for base in found:
        for choice in every_choice(tree["choices"]):
            if choice["id"] not in base:
                continue
            for option in choice["options"]:
                picks = active({**base, choice["id"]: option["value"]})
                if picks is not None and picks not in found and len(found) < most:
                    found.append(picks)
    return found


def every_atom(fragment: Any) -> Iterator[Any]:
    """Every BlueprintAtom in the fragment, under every option of every choice."""
    blueprint_kind, choice_kind = _kinds()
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


def annotate(tree: dict[str, Any], notes: Mapping[str, Any] | None) -> None:
    """Put annotations.yaml's labels, descriptions and display on the tree's choices; a note naming nothing is ignored."""
    for choice in every_choice(tree["choices"]):
        note = (notes or {}).get(choice["id"]) or {}
        choice.update(
            {key: note[key] for key in ("label", "description", "display") if key in note}
        )
        for option in choice["options"]:
            option_note = (note.get("options") or {}).get(option["value"]) or {}
            option.update(
                {key: option_note[key] for key in ("label", "description") if key in option_note}
            )


def active_picks(tree: dict[str, Any], picks: Mapping[str, str] | None = None) -> dict[str, str]:
    """Each active choice's option under `picks`, else its default; a choice with no default must be picked."""
    picks = dict(picks or {})
    active: dict[str, str] = {}

    def walk(choices: list[dict[str, Any]]) -> None:
        for choice in choices:
            values = [option["value"] for option in choice["options"]]
            value = picks.get(choice["id"], choice["default"])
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


def graph(
    blueprint: Any, tree: dict[str, Any], picks: Mapping[str, str] | None = None
) -> dict[str, Any]:
    """The graph `picks` resolve to, with every active choice's option said."""
    active = active_picks(tree, picks)
    return {"name": tree["name"], "picks": active, **resolve(blueprint, active)}


def note_for(tree: dict[str, Any], written: Mapping[str, Any] | None) -> dict[str, Any]:
    """A blueprint's annotations.yaml `choices:`: every choice and option it has, keeping what's already written."""
    notes: dict[str, Any] = {}
    for choice in every_choice(tree["choices"]):
        old = (written or {}).get(choice["id"]) or {}
        note = {"label": choice["id"]} | {
            key: old[key] for key in ("label", "description", "display") if key in old
        }
        note["options"] = {}
        for option in choice["options"]:
            old_option = (old.get("options") or {}).get(option["value"]) or {}
            note["options"][option["value"]] = {"label": option["value"]} | old_option
        notes[choice["id"]] = note
    return notes


def with_choice_notes(text: str, notes: Mapping[str, dict[str, Any]]) -> str:
    """annotations.yaml's text with each named blueprint's `choices:` replaced; identical ones written once (an anchor, then aliases)."""
    import yaml

    lines = text.split("\n")
    anchors: dict[str, str] = {}

    def indent(line: str) -> int:
        return len(line) - len(line.lstrip())

    def entry_line(name: str) -> int:
        return next(i for i, line in enumerate(lines) if line.strip() == f"{name}:")

    # in file order, so an anchor comes before its aliases
    for name in sorted(notes, key=entry_line):
        start = entry_line(name)
        # the file's own indents: the entry's, its keys' one step in, a key's contents one more
        key_indent = indent(next(line for line in lines[start + 1 :] if line.strip()))
        step = key_indent - indent(lines[start])
        end = start + 1
        while end < len(lines) and (not lines[end].strip() or indent(lines[end]) >= key_indent):
            end += 1
        while not lines[end - 1].strip():
            end -= 1
        body = lines[start + 1 : end]
        at = next(
            (
                i
                for i, line in enumerate(body)
                if indent(line) == key_indent and line.strip().startswith("choices:")
            ),
            None,
        )
        if at is not None:
            after = at + 1
            while after < len(body) and indent(body[after]) > key_indent:
                after += 1
            body = body[:at] + body[after:]
        dumped = yaml.safe_dump(
            notes[name], sort_keys=False, default_flow_style=None, width=float("inf")
        )
        if dumped in anchors:
            block = [" " * key_indent + f"choices: *{anchors[dumped]}"]
        else:
            anchor = "choices_" + "_".join(notes[name])
            if anchor in anchors.values():
                anchor += str(len(anchors))
            anchors[dumped] = anchor
            block = [" " * key_indent + f"choices: &{anchor}"]
            block += [" " * (key_indent + step) + line for line in dumped.rstrip("\n").split("\n")]
        lines[start + 1 : end] = body + block
    return "\n".join(lines)


def write_choice_notes() -> list[str]:
    """Write every registered blueprint's choices into annotations.yaml; the ones it has no entry for come back by name."""
    from dimos.robot.all_blueprints import all_blueprints
    from dimos.robot.get_all_blueprints import get_by_name
    from experimental.gateway import annotations as annotation_file

    entries = {
        name: blueprint
        for robot in annotation_file.load()["robots"].values()
        for name, blueprint in robot["blueprints"].items()
    }
    notes, missing = {}, []
    for name in sorted(all_blueprints):
        try:
            tree = describe(name, get_by_name(name))
        except ImportError:
            continue
        if not tree["choices"]:
            continue
        if name not in entries:
            missing.append(name)
            continue
        notes[name] = note_for(tree, entries[name].get("choices"))
    path = annotation_file.SOURCE_FILE
    path.write_text(with_choice_notes(path.read_text(), notes))
    return missing


if __name__ == "__main__":
    # python -m experimental.gateway.choices: write every blueprint's choices into annotations.yaml
    for name in write_choice_notes():
        logger.warning(
            f"{name} has choices but no annotations.yaml entry: add one under its robot, then rerun"
        )
