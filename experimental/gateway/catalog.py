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

"""The /catalog answers: the scan cache joined with annotations.yaml, in one shape per kind of thing."""

from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

from experimental.gateway import annotations as annotation_file, choices
from experimental.gateway.errors import StatusError


def canonical_name(listed: list[dict[str, Any]], name: str) -> str:
    """The name the listing gives a blueprint, given that name or one of its aliases (m20 -> dimos-m20.m20)."""
    return next((entry["name"] for entry in listed if name in (entry.get("aliases") or [])), name)


def names_of(listed: list[dict[str, Any]], name: str) -> list[str]:
    """A blueprint's listed name and its aliases (just `name` when the listing hasn't it)."""
    entry = next((entry for entry in listed if entry["name"] == name), {})
    return [name, *(entry.get("aliases") or [])]


def notes_for(dimos_dir: Path, listed: list[dict[str, Any]]) -> dict[str, Any]:
    """annotations.yaml (the checkout's own when it has one), each blueprint under its listed name (an alias's entry too), resolved against the listing."""
    checkout = dimos_dir / "experimental" / "gateway" / annotation_file.SOURCE_FILE.name
    source = checkout if checkout.exists() else annotation_file.SOURCE_FILE
    loaded = annotation_file.load(source)
    for robot in loaded.get("robots", {}).values():
        robot["blueprints"] = {
            canonical_name(listed, name): note
            for name, note in (robot.get("blueprints") or {}).items()
        }
        if "recommended" in robot:
            robot["recommended"] = [canonical_name(listed, name) for name in robot["recommended"]]
    notes = annotation_file.resolved(loaded, [entry["name"] for entry in listed])
    notes["abilities"], notes["module_abilities"] = annotation_file.load_abilities(source)
    if not notes["abilities"]:
        # a checkout from before abilities: module names outlive it, so the gateway's own list still applies
        notes["abilities"], notes["module_abilities"] = annotation_file.load_abilities()
    return notes


def abilities_of(modules: list[str], notes: dict[str, Any]) -> list[str]:
    """A blueprint's abilities: its modules', in the order annotations.yaml lists abilities."""
    have = {
        ability
        for module in modules
        for ability in notes.get("module_abilities", {}).get(module, [])
    }
    return [ability for ability in notes.get("abilities", {}) if ability in have]


def option_modules(option: dict[str, Any]) -> list[str]:
    """The registry names of the modules an option (or a blueprint) adds, its nested choices' options included."""
    return [module["module"] for module in option.get("modules") or []] + [
        name
        for choice in option.get("choices") or []
        for nested in choice["options"]
        for name in option_modules(nested)
    ]


def labelled_choices(
    record: dict[str, Any], note: dict[str, Any], notes: dict[str, Any]
) -> list[dict[str, Any]]:
    """The blueprint's choice tree with its annotations.yaml labels, and each option's abilities."""
    labelled: list[dict[str, Any]] = copy.deepcopy(record.get("choices") or [])
    choices.annotate({"choices": labelled}, note.get("choices"))
    for choice in choices.every_choice(labelled):
        for option in choice["options"]:
            option["abilities"] = abilities_of(option_modules(option), notes)
    return labelled


def blueprints(
    listed: list[dict[str, Any]], cache: dict[str, Any] | None, notes: dict[str, Any]
) -> list[dict[str, Any]]:
    from dimos.robot.all_blueprints import all_blueprints

    results = (cache or {}).get("results", {})
    annotated = {
        name: blueprint
        for robot in notes["robots"].values()
        for name, blueprint in robot["blueprints"].items()
    }
    found = []
    for entry in listed:
        name = entry["name"]
        aliases = list(entry.get("aliases") or [])
        # a scan from before the blueprint had its listed name has it under an alias
        record = next((results[each] for each in [name, *aliases] if each in results), {})
        note = annotated.get(name) or {}
        ref = record.get("ref") or next(
            (all_blueprints[each] for each in [name, *aliases] if each in all_blueprints), None
        )
        found.append(
            {
                "name": name,
                "aliases": aliases,
                "kind": entry.get("kind", "builtin"),
                "ref": ref,
                "robot": note.get("robot") or record.get("robot"),
                "doc": record.get("doc"),
                "title": note.get("title"),
                "description": note.get("description"),
                "starter": note.get("starter"),
                "hidden": note.get("hidden", annotation_file.HIDDEN_NAME.search(name) is not None),
                "recommended_config": note.get("recommended_config", []),
                "modules": [module["module"] for module in record.get("modules") or []],
                # what it can do under some pick of its choices: the default's modules and every option's
                "abilities": abilities_of(option_modules(record), notes),
                "choices": labelled_choices(record, note, notes),
                "importable": record.get("importable"),
                "import_error": record.get("import_error"),
                "missing_module": record.get("missing_module"),
                "optional_dependency": record.get("optional_dependency"),
                "suggested_extras": record.get("suggested_extras") or [],
                "scanned_at": record.get("scanned_at"),
            }
        )
    return found


def modules(
    cache: dict[str, Any] | None, notes: dict[str, Any] | None = None
) -> list[dict[str, Any]]:
    cache = cache or {}
    robots_of: dict[str, set[str]] = {}
    blueprints_of: dict[str, set[str]] = {}
    for record in cache.get("results", {}).values():
        # what any option runs, not only the default picks
        optional = [
            module
            for choice in choices.every_choice(record.get("choices") or [])
            for option in choice["options"]
            for module in option["modules"]
        ]
        for module in [*(record.get("modules") or []), *optional]:
            blueprints_of.setdefault(module["class"], set()).add(record["name"])
            if record.get("robot"):
                robots_of.setdefault(module["class"], set()).add(record["robot"])
    return [
        {
            **{key: value for key, value in record.items() if key not in ("kind", "rpcs")},
            "robots": sorted(robots_of.get(record["class"], ())),
            "rpcs": [rpc["name"] for rpc in record["rpcs"]],
            "blueprints": sorted(blueprints_of.get(record["class"], ())),
            "abilities": (notes or {}).get("module_abilities", {}).get(record["name"], []),
        }
        for record in sorted(cache.get("modules", {}).values(), key=lambda scanned: scanned["name"])
    ]


def rpcs(cache: dict[str, Any] | None, namespace: str | None = None) -> list[dict[str, Any]]:
    by_class = {listed["class"]: listed for listed in modules(cache)}
    found = []
    for record in sorted(
        (cache or {}).get("modules", {}).values(), key=lambda module_record: module_record["name"]
    ):
        module = f"{namespace}/{record['name']}" if namespace else record["name"]
        found += [
            {
                **rpc,
                "module": module,
                "robots": by_class[record["class"]]["robots"],
                "rpc": f"{module}/{rpc['name']}",
            }
            for rpc in record["rpcs"]
        ]
    return found


def robot_list(notes: dict[str, Any]) -> dict[str, Any]:
    """Robots with their blueprints by name: the blueprints' own details live on the blueprint."""
    return {
        robot_id: {**robot, "blueprints": list(robot["blueprints"])}
        for robot_id, robot in notes["robots"].items()
    }


def errors(cache: dict[str, Any] | None) -> list[str]:
    cache = cache or {}
    found = [
        f"blueprint {result['name']}: {result['import_error']}"
        for result in cache.get("results", {}).values()
        if not result["importable"]
    ]
    return found + [error for error in cache.get("errors", []) if error.startswith("module ")]


class FieldError(StatusError, ValueError):
    status = 400


def pick(answer: dict[str, Any], fields: str | None) -> dict[str, Any]:
    """Keep only the dot paths in `fields` (comma-separated), and `scan`; a path through a list or map applies to each element."""
    if not fields:
        return answer
    tree: dict[str, Any] = {"scan": True}
    for path in filter(None, (field.strip() for field in fields.split(","))):
        node = tree
        parts = path.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {}) if node.get(part) is not True else {}
        node[parts[-1]] = True
    picked: dict[str, Any] = _pick(answer, tree, "")
    return picked


def _pick(value: Any, tree: dict[str, Any] | bool, at: str) -> Any:
    if isinstance(tree, bool):
        return value
    if isinstance(value, list):
        return [_pick(item, tree, at) for item in value]
    if not isinstance(value, dict):
        raise FieldError(f"{at} has no fields")
    if (
        not any(key in value for key in tree)
        and value
        and all(isinstance(child, dict) for child in value.values())
    ):
        return {key: _pick(item, tree, at) for key, item in value.items()}
    unknown = [key for key in tree if key not in value and key != "scan"]
    if unknown:
        raise FieldError(f"no field {', '.join(f'{at}{unknown_key}' for unknown_key in unknown)}")
    return {key: _pick(value[key], sub, f"{at}{key}.") for key, sub in tree.items() if key in value}
