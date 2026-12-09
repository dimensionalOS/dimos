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

"""A blueprint as its code wrote it, before any choice is applied, everything it stores: one tree a client resolves itself (dimos-react's resolveBlueprint)."""

from __future__ import annotations

from collections.abc import Mapping
import dataclasses
import enum
import functools
import json
import math
from pathlib import Path
import re
from typing import Any

from experimental.gateway import constants

# every stored field of dimos/core/coordination/blueprints.py's dataclasses (and TransportSpec), and where the tree shows it
FIELDS: dict[str, dict[str, str]] = {
    "StreamRef": {"name": "streams key", "type": "streams.type", "direction": "streams.direction"},
    "ModuleRef": {
        "name": "module_refs key",
        "spec": "module_refs.spec",
        "optional": "module_refs.optional",
    },
    "HostedPlacement": {
        "module_names": "hosted call (modules, when not the whole node)",
        "host": "hosted.host",
        "tags": "hosted.tags",
        "local": "hosted.local",
        "prefer": "hosted.prefer",
        "minimum": "hosted.minimum",
    },
    "BlueprintAtom": {
        "kwargs": "kwargs",
        "module": "module",
        "streams": "streams",
        "module_refs": "module_refs",
        "instance_name": "name, and the namespace calls that prefixed it",
    },
    "Blueprint": {
        "blueprints": "a module node (or blueprint.modules for several)",
        "disabled_modules_tuple": "disabled_modules call",
        "transport_map": "transports call",
        "global_config_overrides": "global_config call",
        "remapping_map": "remappings and namespace calls",
        "requirement_checks": "requirements call",
        "configurator_checks": "configurators call",
        "hosted_placements": "hosted calls",
    },
    "ChoiceAtom": {"name": "choice", "choices": "choices", "default": "default"},
    "MetaBlueprint": {"blueprints": "autoconnect", "_operations": "calls"},
    "_BlueprintOperation": {"method": "calls key", "args": "calls value", "kwargs": "calls value"},
    "TransportSpec": {
        "cls": "transport.$type",
        "args": "transport.args",
        "kwargs": "transport.kwargs",
    },
}
# (class, field) left out, and why; empty: everything stored is served
NOT_SERIALIZED: dict[tuple[str, str], str] = {}
# every BlueprintProtocol method: a call on a node, as {method: its arguments}
OPERATIONS = (
    "remappings",
    "namespace",
    "transports",
    "global_config",
    "disabled_modules",
    "hosted",
    "requirements",
    "configurators",
)
ADDRESS = re.compile(r" at 0x[0-9a-fA-F]+")


def _path(kind: Any) -> str:
    from experimental.gateway.introspect import type_name

    return type_name(kind)


def _secret(key: Any) -> bool:
    from experimental.gateway.introspect import is_secret_name

    return isinstance(key, str) and is_secret_name(key)


def tagged(value: Any, within: frozenset[int] = frozenset()) -> Any:
    """Any value as JSON: plain JSON as is, the rest tagged with its type ($type, $class, $function); a secret key's value as •••."""
    from pydantic import BaseModel

    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else {"$type": "float", "repr": repr(value)}
    # a value inside itself is shown by its repr
    if id(value) in within:
        return {"$type": _path(type(value)), "repr": ADDRESS.sub("", repr(value))}
    deeper = functools.partial(tagged, within=within | {id(value)})

    def fields(items: Mapping[Any, Any]) -> dict[str, Any]:
        return {
            str(key): constants.HIDDEN if _secret(key) else deeper(item)
            for key, item in items.items()
        }

    if isinstance(value, type):
        return {"$class": _path(value)}
    if isinstance(value, enum.Enum):
        return {"$type": _path(type(value)), "value": deeper(value.value)}
    if isinstance(value, Path):
        from experimental.gateway.introspect import catalog_value

        # a packaged (LFS) path by its name: reading it would fetch the file
        return {"$type": _path(type(value)), "value": str(catalog_value(value)[0])}
    if isinstance(value, Mapping):
        if all(isinstance(key, str) for key in value):
            return fields(value)
        return {
            "$type": "dict",
            "items": [[deeper(key), deeper(item)] for key, item in value.items()],
        }
    if isinstance(value, (list, tuple)):
        return [deeper(item) for item in value]
    if isinstance(value, (set, frozenset)):
        return {
            "$type": _path(type(value)),
            "items": sorted((deeper(item) for item in value), key=repr),
        }
    if isinstance(value, functools.partial):
        return {
            "$type": "functools.partial",
            "function": deeper(value.func),
            "args": deeper(value.args),
            "kwargs": deeper(value.keywords),
        }
    if isinstance(value, BaseModel):
        return {"$type": _path(type(value)), "fields": fields(dict(value))}
    if dataclasses.is_dataclass(value):
        return {
            "$type": _path(type(value)),
            "fields": fields(
                {field.name: getattr(value, field.name) for field in dataclasses.fields(value)}
            ),
        }
    encode = getattr(value, "cbor_encode", None)
    if callable(encode):
        # transports and configurators cross processes as these plain fields
        return {"$type": _path(type(value)), "fields": fields(encode())}
    if callable(value) and hasattr(value, "__qualname__"):
        return {"$function": f"{getattr(value, '__module__', '')}.{value.__qualname__}"}
    if type(value).__module__ == "numpy" or type(value).__module__.startswith("numpy."):
        return {"$type": _path(type(value)), "value": deeper(value.tolist())}
    attributes = _attributes(value)
    if attributes:
        # a plain object (a message, a pose): its public attributes
        return {"$type": _path(type(value)), "fields": fields(attributes)}
    return {"$type": _path(type(value)), "repr": ADDRESS.sub("", repr(value))}


def _attributes(value: Any) -> dict[str, Any]:
    """An object's public data attributes, from its __slots__ (every class's) and its __dict__."""
    names = [
        name
        for cls in type(value).__mro__
        for name in (
            [cls.__slots__]
            if isinstance(getattr(cls, "__slots__", ()), str)
            else getattr(cls, "__slots__", ())
        )
    ]
    names += list(getattr(value, "__dict__", {}))
    found = {}
    for name in dict.fromkeys(names):
        if name.startswith("_") or not hasattr(value, name):
            continue
        attribute = getattr(value, name)
        if not callable(attribute) or isinstance(attribute, type):
            found[name] = attribute
    return found


@functools.cache
def _config_fields(module: type) -> dict[str, Any]:
    """The module's config fields: type, default, description, whether secret (a secret's default as •••)."""
    from experimental.gateway.introspect import module_args

    try:
        found = module_args(module)
    except Exception as error:  # a config class is the module's own code
        return {"error": f"{type(error).__name__}: {error}"}
    return {
        name: entry | {"default": constants.HIDDEN} if entry.get("secret") else entry
        for name, entry in found.items()
    }


def _transport(name: str, kind: Any, spec: Any) -> dict[str, Any]:
    """A pinned transport: the topic the graph shows, the string .namespace() moves (null: it can't), and the transport."""
    from dimos.core.stream import TransportSpec
    from dimos.core.transport import PubSubTransport
    from experimental.gateway.introspect import spec_topic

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
    if isinstance(spec, TransportSpec):
        shown: Any = {
            "$type": _path(spec.cls),
            "args": tagged(spec.args),
            "kwargs": tagged(dict(spec.kwargs)),
        }
    else:
        shown = tagged(spec)
    return {"stream": name, "type": _path(kind), "topic": topic, "raw": raw, "transport": shown}


def _remapping(module: Any, old: str, new: Any) -> dict[str, Any]:
    """One .remappings() entry: its module by class or instance name, the stream, and its new name or the class it's handed."""
    key = {"instance": module} if isinstance(module, str) else {"class": _path(module)}
    return {**key, "stream": old, "to": new if isinstance(new, str) else tagged(new)}


def _hosted(host: Any, tags: Any, prefer: Any, local: Any, minimum: Any) -> dict[str, Any]:
    """A .hosted() call's arguments, the ones left at their defaults left out, as code writes it."""
    given = {
        "host": host,
        "tags": tags or None,
        "prefer": prefer,
        "local": local or None,
        "minimum": minimum or None,
    }
    return {key: tagged(value) for key, value in given.items() if value is not None}


def _namespace(prefix: str, shared: Any, share_tf: bool) -> dict[str, Any]:
    found: dict[str, Any] = {"prefix": prefix}
    if shared:
        found["shared"] = sorted(shared)
    if not share_tf:
        found["share_tf"] = False
    return found


def _call(operation: Any) -> dict[str, Any]:
    """A deferred MetaBlueprint call as written; by name, since a run's checkout may be an older dimos."""
    method, args, kwargs = operation.method.__name__, operation.args, dict(operation.kwargs)
    if method == "remappings":
        return {method: [_remapping(module, old, new) for module, old, new in args[0]]}
    if method == "transports":
        return {method: [_transport(name, kind, spec) for (name, kind), spec in args[0].items()]}
    if method == "disabled_modules":
        return {method: [_path(module) for module in args]}
    if method == "global_config":
        return {method: tagged(kwargs)}
    if method == "hosted":
        return {method: _hosted(**kwargs)}
    if method == "namespace":
        return {method: _namespace(args[0], kwargs.get("shared", ()), kwargs.get("share_tf", True))}
    if method in ("requirements", "configurators"):
        return {method: tagged(args)}
    # a call this gateway doesn't know yet: test_composition fails until it's named in OPERATIONS
    return {method: {"args": tagged(args), "kwargs": tagged(kwargs)}}


def _peel_namespaces(
    blueprint: Any,
) -> tuple[dict[int, str], dict[tuple[str, str], Any], list[dict[str, Any]]]:
    """Undo a concrete Blueprint's .namespace() (applied at once): names and remappings before it, and the calls, innermost first."""
    atoms = list(blueprint.blueprints)
    names = {id(atom): atom.name for atom in atoms}
    remap = dict(blueprint.remapping_map)
    calls: list[dict[str, Any]] = []
    while atoms and all("/" in names[id(atom)] for atom in atoms):
        prefixes = {names[id(atom)].split("/")[0] for atom in atoms}
        # .namespace() also sets each atom's instance_name kwarg; without it the "/" came from the author
        if len(prefixes) != 1 or any(
            atom.kwargs.get("instance_name") != atom.name for atom in atoms
        ):
            break
        (prefix,) = prefixes
        before: dict[tuple[str, str], Any] = {}
        shared: set[str] = set()
        tf_prefixed = False
        for atom in atoms:
            name = names[id(atom)]
            inner = name[len(prefix) + 1 :]
            for stream in atom.streams:
                if (name, stream.name) not in remap:
                    # only a shared name, not remapped before, gets no entry
                    shared.add(stream.name)
                    continue
                value = remap.pop((name, stream.name))
                if not isinstance(value, str):
                    before[inner, stream.name] = value
                elif value.startswith(prefix + "/"):
                    unprefixed = value[len(prefix) + 1 :]
                    tf_prefixed |= unprefixed == "tf"
                    if unprefixed != stream.name:
                        before[inner, stream.name] = unprefixed
                else:
                    shared.add(value)
                    before[inner, stream.name] = value
            # module-ref remappings keep their values under the new name
            for (instance, ref), value in list(remap.items()):
                if instance == name and not isinstance(value, str):
                    before[inner, ref] = remap.pop((instance, ref))
            names[id(atom)] = inner
        # what's left was keyed by names this blueprint doesn't have; it stays as stored
        remap = {**before, **remap}
        calls.insert(
            0,
            {
                "namespace": _namespace(
                    prefix, shared if tf_prefixed else shared - {"tf"}, not tf_prefixed
                )
            },
        )
    return names, remap, calls


def _class_entry(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    """What every instance of a module class shares: names, streams by their own names, references and config fields."""
    path = _path(atom.module)
    return {
        "name": atom.module.name,
        "registry": registry_names.get(path, atom.module.__name__),
        "streams": {
            stream.name: {"direction": stream.direction, "type": _path(stream.type)}
            for stream in atom.streams
        },
        "module_refs": {
            ref.name: {"spec": _path(ref.spec), "optional": ref.optional}
            for ref in atom.module_refs
        },
        # its config class's fields, with their types and defaults
        "config": _config_fields(atom.module),
    }


class _Tree:
    """Builds one blueprint's tree, noting each module class it meets for `classes`."""

    def __init__(self, registry_names: Mapping[str, str]) -> None:
        self.registry_names = registry_names
        self.classes: dict[str, Any] = {}

    def module(self, atom: Any, name: str) -> dict[str, Any]:
        """A module as Module.blueprint(**kwargs) wrote it: its class and the kwargs as given."""
        path = _path(atom.module)
        if path not in self.classes:
            self.classes[path] = _class_entry(atom, self.registry_names)
        kwargs = dict(atom.kwargs)
        if "instance_name" in kwargs:
            # the name before any namespace: the author's, or none (the class's)
            if name == atom.module.name:
                del kwargs["instance_name"]
            else:
                kwargs["instance_name"] = name
        return {"module": path, "kwargs": tagged(kwargs)}

    def leaf(self, blueprint: Any) -> dict[str, Any]:
        """A concrete Blueprint: Module.blueprint(...) and the calls made on it, which it applied at once (recovered here)."""
        names, remap, calls = _peel_namespaces(blueprint)
        atoms = list(blueprint.blueprints)
        modules = [self.module(atom, names[id(atom)]) for atom in atoms]
        by_name = {names[id(atom)]: atom for atom in atoms}
        classes = [atom.module for atom in atoms]
        before = []
        for (instance, old), new in remap.items():
            atom = by_name.get(instance)
            # by its class, as code usually writes it, when that names this one module
            if (
                atom is not None
                and classes.count(atom.module) == 1
                and instance == atom.module.name
            ):
                before.append(_remapping(atom.module, old, new))
            else:
                before.append(_remapping(instance, old, new))
        if before:
            calls.insert(0, {"remappings": before})
        if blueprint.transport_map:
            transports = [
                _transport(name, kind, spec)
                for (name, kind), spec in blueprint.transport_map.items()
            ]
            calls.append({"transports": transports})
        if blueprint.global_config_overrides:
            calls.append({"global_config": tagged(dict(blueprint.global_config_overrides))})
        if blueprint.disabled_modules_tuple:
            calls.append(
                {"disabled_modules": [_path(each) for each in blueprint.disabled_modules_tuple]}
            )
        every = [atom.name for atom in atoms]
        for placement in getattr(blueprint, "hosted_placements", ()):
            hosted = _hosted(
                placement.host,
                dict(placement.tags),
                placement.prefer,
                placement.local,
                dict(placement.minimum),
            )
            if list(placement.module_names) != every:
                hosted["modules"] = list(placement.module_names)
            calls.append({"hosted": hosted})
        for method, checks in (
            ("requirements", getattr(blueprint, "requirement_checks", ())),
            ("configurators", getattr(blueprint, "configurator_checks", ())),
        ):
            if checks:
                calls.append({method: tagged(checks)})
        found = modules[0] if len(modules) == 1 else {"blueprint": modules}
        return {**found, "calls": calls} if calls else found

    def node(self, fragment: Any) -> dict[str, Any]:
        """A concrete Blueprint (a module and its calls), a choice, or an autoconnect and its calls."""
        from experimental.gateway.choices import _kinds

        blueprint_kind, choice_kind = _kinds()
        if isinstance(fragment, blueprint_kind):
            return self.leaf(fragment)
        if choice_kind is not None and isinstance(fragment, choice_kind):
            return {
                "choice": fragment.name,
                "default": fragment.default,
                "choices": {value: self.node(option) for value, option in fragment.choices.items()},
            }
        found: dict[str, Any] = {"autoconnect": [self.node(child) for child in fragment.blueprints]}
        calls = [_call(each) for each in getattr(fragment, "_operations", ())]
        return {**found, "calls": calls} if calls else found


def composition(blueprint: Any, registry_names: Mapping[str, str] | None = None) -> dict[str, Any]:
    """`tree`: the blueprint as its code wrote it, calls on each node in order, nothing applied; `classes`: module classes, once."""
    from experimental.gateway.choices import _registry_names

    tree = _Tree(_registry_names() if registry_names is None else registry_names)
    return {"tree": tree.node(blueprint), "classes": tree.classes}


def shared_subtrees(tree: Any) -> Any:
    """The tree with equal nodes made one object, so YAML writes a repeated one once (an anchor) and refers to it after."""
    seen: dict[str, Any] = {}

    def walk(item: Any) -> Any:
        if isinstance(item, list):
            return [walk(each) for each in item]
        if not isinstance(item, dict):
            return item
        item = {key: walk(value) for key, value in item.items()}
        if {"module", "autoconnect", "choice"} & set(item):
            return seen.setdefault(json.dumps(item, sort_keys=True), item)
        return item

    return walk(tree)


def to_yaml(tree: Any) -> str:
    """The tree as YAML, a repeated node written once (anchored by its module or choice) and referred to after."""
    import yaml

    class Dumper(yaml.SafeDumper):
        def generate_anchor(self, node: Any) -> str:
            labels = {
                key.value: value.value
                for key, value in getattr(node, "value", [])
                if isinstance(getattr(value, "value", None), str)
            }
            label = (labels.get("module") or labels.get("choice") or "autoconnect").rsplit(".", 1)[
                -1
            ]
            used = sum(anchor.startswith(label) for anchor in self.anchors.values() if anchor)
            return label if not used else f"{label}_{used + 1}"

    def short_list(dumper: Any, items: list[Any]) -> Any:
        # a list of plain values on one line, as code writes (0.32, 0.0, -0.013)
        flat = all(not isinstance(item, (dict, list)) for item in items)
        return dumper.represent_sequence("tag:yaml.org,2002:seq", items, flow_style=flat)

    def mapping(dumper: Any, items: dict[str, Any]) -> Any:
        # a remapping on one line, as code writes (DimSlam, "imu", "lidar_imu")
        flat = "stream" in items and all(
            not isinstance(item, (dict, list)) for item in items.values()
        )
        return dumper.represent_mapping("tag:yaml.org,2002:map", items, flow_style=flat)

    Dumper.add_representer(list, short_list)
    Dumper.add_representer(dict, mapping)
    return yaml.dump(shared_subtrees(tree), Dumper=Dumper, sort_keys=False, width=120)
