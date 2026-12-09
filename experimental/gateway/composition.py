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

"""A blueprint before any choice is applied, everything it stores, as JSON a client resolves itself (dimos-react's resolveBlueprint)."""

from __future__ import annotations

from collections.abc import Mapping
import dataclasses
import enum
import functools
import math
from pathlib import Path
import re
from typing import Any

from experimental.gateway import constants

# every stored field of dimos/core/coordination/blueprints.py's dataclasses (and TransportSpec), and the JSON key it's under
FIELDS: dict[str, dict[str, str]] = {
    "StreamRef": {"name": "name", "type": "type", "direction": "direction"},
    "ModuleRef": {"name": "name", "spec": "spec", "optional": "optional"},
    "HostedPlacement": {
        "module_names": "modules",
        "host": "host",
        "tags": "tags",
        "local": "local",
        "prefer": "prefer",
        "minimum": "minimum",
    },
    "BlueprintAtom": {
        "kwargs": "kwargs",
        "module": "class",
        "streams": "streams",
        "module_refs": "module_refs",
        "instance_name": "instance_name",
    },
    "Blueprint": {
        "blueprints": "modules",
        "disabled_modules_tuple": "disabled_modules",
        "transport_map": "transports",
        "global_config_overrides": "global_config",
        "remapping_map": "remappings",
        "requirement_checks": "requirements",
        "configurator_checks": "configurators",
        "hosted_placements": "hosted",
    },
    "ChoiceAtom": {"name": "id", "choices": "options", "default": "default"},
    "MetaBlueprint": {"blueprints": "parts", "_operations": "operations"},
    # an operation's arguments are its own keys (see OPERATIONS)
    "_BlueprintOperation": {"method": "op", "args": "op", "kwargs": "op"},
    "TransportSpec": {
        "cls": "transport.$type",
        "args": "transport.args",
        "kwargs": "transport.kwargs",
    },
}
# (class, field) left out, and why; empty: everything stored is served
NOT_SERIALIZED: dict[tuple[str, str], str] = {}
# every BlueprintProtocol method, each a MetaBlueprint operation, and the keys its arguments are under
OPERATIONS: dict[str, tuple[str, ...]] = {
    "disabled_modules": ("classes",),
    "transports": ("entries",),
    "global_config": ("values",),
    "hosted": ("host", "tags", "prefer", "local", "minimum"),
    "remappings": ("entries",),
    "namespace": ("prefix", "shared", "share_tf"),
    "requirements": ("checks",),
    "configurators": ("checks",),
}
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
    """A pinned transport: the topic the graph shows, the string .namespace() moves (null: it can't) and the transport itself."""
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
    return {"name": name, "type": _path(kind), "topic": topic, "raw": raw, "transport": shown}


def _module_key(module: Any) -> dict[str, str]:
    """How .remappings() names a module: an instance name, or a class (its one instance, else its default name)."""
    if isinstance(module, str):
        return {"instance": module}
    return {"class": _path(module), "name": module.name}


def _to(new: Any) -> Any:
    """A remapping's target: a stream name, or a class or Spec for a module reference (which wires no stream)."""
    return new if isinstance(new, str) else tagged(new)


def _atom(atom: Any, registry_names: Mapping[str, str]) -> dict[str, Any]:
    path = _path(atom.module)
    return {
        "name": atom.name,
        "instance_name": atom.instance_name,
        "class": path,
        "module": registry_names.get(path, atom.module.__name__),
        "streams": [
            {"name": stream.name, "type": _path(stream.type), "direction": stream.direction}
            for stream in atom.streams
        ],
        "module_refs": [
            {"name": ref.name, "spec": _path(ref.spec), "optional": ref.optional}
            for ref in atom.module_refs
        ],
        # what the blueprint passes it, as given
        "kwargs": tagged(atom.kwargs),
        # its config class's fields, with their types and defaults
        "config": _config_fields(atom.module),
    }


def _placement(placement: Any) -> dict[str, Any]:
    return {
        "modules": list(placement.module_names),
        "host": placement.host,
        "tags": tagged(dict(placement.tags)),
        "local": placement.local,
        "prefer": placement.prefer,
        "minimum": tagged(dict(placement.minimum)),
    }


def _operation(operation: Any) -> dict[str, Any]:
    """A deferred MetaBlueprint call, unapplied; by name, since a run's checkout may be an older dimos."""
    method, args, kwargs = operation.method.__name__, operation.args, dict(operation.kwargs)
    if method == "remappings":
        entries = [
            {"module": _module_key(module), "stream": old, "to": _to(new)}
            for module, old, new in args[0]
        ]
        return {"op": method, "entries": entries}
    if method == "transports":
        return {
            "op": method,
            "entries": [_transport(name, kind, spec) for (name, kind), spec in args[0].items()],
        }
    if method == "disabled_modules":
        return {"op": method, "classes": [_path(module) for module in args]}
    if method == "global_config":
        return {"op": method, "values": tagged(kwargs)}
    if method == "hosted":
        return {"op": method, **tagged(kwargs)}
    if method == "namespace":
        return {
            "op": method,
            "prefix": args[0],
            "shared": list(kwargs.get("shared", ())),
            "share_tf": kwargs.get("share_tf", True),
        }
    if method in ("requirements", "configurators"):
        return {"op": method, "checks": tagged(args)}
    # an operation this gateway doesn't know yet: test_composition fails until it's named in OPERATIONS
    return {"op": method, "args": tagged(args), "kwargs": tagged(kwargs)}


def composition(fragment: Any, registry_names: Mapping[str, str] | None = None) -> dict[str, Any]:
    """The blueprint as composed: blueprint, meta and choice nodes, nothing applied (remappings, namespaces and picks kept as written)."""
    from experimental.gateway.choices import _kinds, _registry_names

    registry_names = _registry_names() if registry_names is None else registry_names
    blueprint_kind, choice_kind = _kinds()
    if isinstance(fragment, blueprint_kind):
        return {
            "kind": "blueprint",
            "modules": [_atom(atom, registry_names) for atom in fragment.blueprints],
            "disabled_modules": [_path(module) for module in fragment.disabled_modules_tuple],
            "remappings": [
                {"instance": instance, "stream": old, "to": _to(new)}
                for (instance, old), new in fragment.remapping_map.items()
            ],
            "transports": [
                _transport(name, kind, spec)
                for (name, kind), spec in fragment.transport_map.items()
            ],
            "global_config": tagged(dict(fragment.global_config_overrides)),
            "requirements": tagged(getattr(fragment, "requirement_checks", ())),
            "configurators": tagged(getattr(fragment, "configurator_checks", ())),
            "hosted": [
                _placement(placement) for placement in getattr(fragment, "hosted_placements", ())
            ],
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
    return {
        "kind": "meta",
        "parts": [composition(child, registry_names) for child in fragment.blueprints],
        "operations": [_operation(each) for each in getattr(fragment, "_operations", ())],
    }
