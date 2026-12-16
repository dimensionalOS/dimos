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

from __future__ import annotations

import asyncio
import base64
from collections import Counter, defaultdict
from collections.abc import Awaitable, Callable
import contextlib
from dataclasses import fields as dataclass_fields, is_dataclass
import enum
import functools
import importlib
import importlib.util
import inspect
import io
import json
import os
from pathlib import Path
import re
import signal
import sys
import time
import typing
from typing import Any

MARKER = "@@DIMOS_GATEWAY@@"


class IntrospectError(Exception):
    pass


class Cache:
    """One shared computation per key, kept for `ttl` seconds from its start; a failure isn't kept."""

    def __init__(self) -> None:
        self.entries: dict[str, tuple[float, asyncio.Future[Any]]] = {}

    def forget(self, key: str) -> None:
        self.entries.pop(key, None)

    def forget_name(self, name: str) -> None:
        """Every introspection of one blueprint or module (its blueprint, config, source...), from any checkout."""
        self.entries = {
            key: entry
            for key, entry in self.entries.items()
            if key.split("\t")[0].split(" ")[1:2] != [name]
        }

    async def get(self, key: str, ttl: float, compute: Callable[[], Awaitable[Any]]) -> Any:
        # keys include request args, so expired entries go or they pile up for days
        now = time.monotonic()
        self.entries = {
            cache_key: entry for cache_key, entry in self.entries.items() if entry[0] > now
        }
        if key not in self.entries:
            self.entries[key] = (now + ttl, asyncio.ensure_future(compute()))
        task = self.entries[key][1]
        try:
            return await asyncio.shield(task)
        except Exception:
            if key in self.entries and self.entries[key][1] is task:
                del self.entries[key]
            raise


async def run_child(
    dimos_dir: Path,
    args: list[str],
    stdin: Any = None,
    timeout: float | None = None,
    python: str | None = None,
) -> dict[str, Any]:
    """Introspect in dimos_dir's python, or (python given: another checkout, a run's) with this file in that one."""
    # imported here: this file also runs alone in checkouts whose gateway may have no constants.py
    from experimental.gateway import constants

    if timeout is None:
        timeout = constants.INTROSPECT_TIMEOUT_S
    child = await asyncio.create_subprocess_exec(
        *(child_command(dimos_dir) if python is None else foreign_command(python)),
        *args,
        cwd=dimos_dir,
        stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE,
        start_new_session=True,
    )
    try:
        stdout, stderr = await asyncio.wait_for(
            child.communicate(json.dumps(stdin).encode()), timeout
        )
    except asyncio.TimeoutError:
        kill_group(child.pid)
        await child.wait()
        raise IntrospectError(f"introspecting {' '.join(args)} took over {timeout:.0f} s")
    _, found, answer = stdout.decode("utf-8", "replace").rpartition(MARKER)
    if not found:
        tail = (stderr.decode("utf-8", "replace").strip().splitlines() or ["no output"])[-1]
        raise IntrospectError(f"introspection failed (exit {child.returncode}): {tail}")
    value: dict[str, Any] = json.loads(answer.strip().splitlines()[0])
    if isinstance(value.get("error"), str):
        raise IntrospectError(value["error"])
    return value


def child_command(dimos_dir: Path) -> list[str]:
    from experimental.gateway.store import python_for

    # the served checkout may be another one than this gateway's (Desktop runs a pinned copy of the gateway against
    # the user's checkout), with an older gateway or none in it: this file runs in its python either way
    return foreign_command(python_for(dimos_dir))


def foreign_command(python: str) -> list[str]:
    # the checkout may have no gateway or an older one, so this file runs there, importing that checkout's dimos;
    # the gateway's checkout goes last on the path, and experimental.gateway is pinned to this gateway's helpers (a
    # checkout's own, maybe older, experimental/gateway/ would otherwise come first)
    run = (
        "import os, runpy, sys, types\n"
        "sys.argv.pop(0)\n"
        "root = sys.argv.pop(0)\n"
        "sys.path.append(root)\n"
        "helpers = types.ModuleType('experimental.gateway')\n"
        "helpers.__path__ = [os.path.join(root, 'experimental', 'gateway')]\n"
        "sys.modules['experimental.gateway'] = helpers\n"
        # a startup hook (a sitecustomize, a venv .pth) may have imported another checkout's dimos already
        "for name in [loaded for loaded in sys.modules if loaded == 'dimos' or loaded.startswith('dimos.')]:\n"
        "    del sys.modules[name]\n"
        "runpy.run_path(sys.argv[0], run_name='__main__')\n"
    )
    here = Path(__file__).resolve()
    return [python, "-c", run, str(here.parents[2]), str(here)]


def kill_group(pid: int) -> None:
    with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(pid, signal.SIGKILL)


def emit(value: dict[str, Any]) -> None:
    sys.stdout.write("\n" + MARKER + json.dumps(value, default=str) + "\n")
    sys.stdout.flush()


def type_name(kind: Any) -> str:
    module = getattr(kind, "__module__", "")
    name = getattr(kind, "__qualname__", None) or getattr(kind, "__name__", None) or repr(kind)
    return str(name) if module in ("builtins", "") else f"{module}.{name}"


def catalog_value(value: Any) -> tuple[Any, bool]:
    """Preview packaged paths by name. Only project containers that hold one."""
    from pydantic import BaseModel

    found = False

    def preview(item: Any) -> Any:
        nonlocal found
        if isinstance(item, Path):
            from dimos.utils.data import LfsPath

            if isinstance(item, LfsPath):
                found = True
                # Instance operations resolve the file. Older served checkouts also store its name here.
                return Path(object.__getattribute__(item, "_lfs_filename"))
            return item
        if isinstance(item, BaseModel):
            item = dict(item)
        elif is_dataclass(item) and not isinstance(item, type):
            item = {field.name: getattr(item, field.name) for field in dataclass_fields(item)}
        if isinstance(item, dict):
            return {key: preview(child) for key, child in item.items()}
        if isinstance(item, (list, tuple)):
            return [preview(child) for child in item]
        return item

    result = preview(value)
    return (result if found else value), found


def jsonable(value: Any) -> Any:
    def text(unencodable: Any) -> Any:
        if isinstance(unencodable, enum.Enum):
            return unencodable.value
        return re.sub(r" at 0x[0-9a-fA-F]+", "", str(unencodable))

    try:
        return json.loads(json.dumps(value, default=text))
    except (TypeError, ValueError):
        return text(repr(value))


def first_line(target: Any) -> str:
    doc = inspect.getdoc(target) or ""
    return doc.strip().split("\n\n")[0].replace("\n", " ")[:300]


def own_doc(cls: Any) -> str:
    for base in getattr(cls, "__mro__", (cls,)):
        if str(getattr(base, "__module__", "")).startswith("dimos.core."):
            break
        doc = base.__dict__.get("__doc__")
        if isinstance(doc, str) and doc.strip():
            return inspect.cleandoc(doc)
    return ""


def relative_to_checkout(file: str) -> str:
    import dimos

    path = Path(file).resolve()
    root = Path(dimos.__file__).resolve().parents[1]
    return str(path.relative_to(root)) if path.is_relative_to(root) else str(path)


def source_of(target: Any) -> dict[str, Any]:
    try:
        file = inspect.getsourcefile(target)
        line = inspect.getsourcelines(target)[1]
    except (TypeError, OSError):
        return {"file": None, "line": None}
    return {"file": relative_to_checkout(file) if file else None, "line": line if file else None}


def blueprint_source(name: str) -> dict[str, Any]:
    """A blueprint's (or registered module's) file and line, found without importing it (only its parent packages)."""
    from dimos.robot.all_blueprints import all_blueprints, all_modules

    if name in all_modules:
        path, _, attribute = all_modules[name].rpartition(".")
        line = re.compile(rf"class\s+{re.escape(attribute)}\b")
    else:
        path, _, attribute = (all_blueprints.get(name) or entry_point_target(name)).partition(":")
        line = re.compile(rf"{re.escape(attribute)}\s*(:|=(?!=))")
    try:
        spec = importlib.util.find_spec(path) if path else None
    except Exception:  # a parent package's __init__ can raise anything
        spec = None
    if spec is None or not spec.origin or not spec.origin.endswith(".py"):
        return {"file": None, "line": None}
    lines = Path(spec.origin).read_text("utf-8", "replace").splitlines()
    found = next((number for number, text in enumerate(lines, 1) if line.match(text)), 1)
    return {"file": relative_to_checkout(spec.origin), "line": found}


def params(function: Any) -> list[dict[str, Any]]:
    try:
        signature = inspect.signature(function)
    except (TypeError, ValueError):
        return []
    return [
        {
            "name": name,
            "type": None
            if param.annotation is inspect.Parameter.empty
            else getattr(param.annotation, "__name__", str(param.annotation)),
            "default": None if param.default is inspect.Parameter.empty else repr(param.default),
            "required": param.default is inspect.Parameter.empty,
            "choices": choices(param.annotation),
        }
        for name, param in signature.parameters.items()
        if name not in ("self", "cls")
    ]


def return_type(function: Any) -> str | None:
    try:
        annotation = inspect.signature(function).return_annotation
    except (TypeError, ValueError):
        return None
    if annotation is inspect.Signature.empty:
        return None
    return str(getattr(annotation, "__name__", annotation)).replace("typing.", "")


@functools.cache
def base_rpcs() -> frozenset[str]:
    from dimos.core.module import Module

    return frozenset(dict(Module.rpcs))


def rpcs(cls: Any) -> list[dict[str, Any]]:
    """The module's own RPCs (not every Module's), each saying whether it's also a skill."""
    found = []
    for name, function in sorted(dict(getattr(cls, "rpcs", {}) or {}).items()):
        skill = bool(getattr(function, "__skill__", False))
        if skill or name not in base_rpcs():
            found.append(
                {
                    "name": name,
                    "params": params(function),
                    "return_type": return_type(function),
                    "doc": inspect.getdoc(function) or "",
                    "skill": skill,
                }
            )
    return found


def spec_topic(spec: Any) -> str | None:
    kwargs = getattr(spec, "kwargs", None)
    if isinstance(kwargs, dict) and isinstance(kwargs.get("topic"), str):
        return str(kwargs["topic"])
    args = getattr(spec, "args", None)
    topic = args[0] if isinstance(args, tuple) and args else getattr(spec, "topic", None)
    # a Topic object (LCM/Zenoh specs) carries the string; Zenoh's has its "dimos/" namespace
    topic = getattr(topic, "topic", topic)
    if not isinstance(topic, str):
        return None
    return "/" + topic.removeprefix("dimos/").lstrip("/")


def blueprint_modules(blueprint: Any, registry_names: dict[str, str]) -> list[dict[str, Any]]:
    remap, pinned = dict(blueprint.remapping_map), dict(blueprint.transport_map)
    wired: dict[str, set[Any]] = defaultdict(set)
    for atom in blueprint.active_blueprints:
        for stream in atom.streams:
            effective = remap.get((atom.name, stream.name), stream.name)
            if isinstance(effective, str):
                wired[effective].add(stream.type)

    def wire(atom: Any, stream: Any) -> str | None:
        effective = remap.get((atom.name, stream.name), stream.name)
        return effective if isinstance(effective, str) else None

    def topic(atom: Any, stream: Any) -> str | None:
        effective = wire(atom, stream)
        if effective is None:
            return None
        spec = pinned.get((effective, stream.type))
        if spec is not None:
            return spec_topic(spec)
        return f"/{effective}" if len(wired[effective]) == 1 else None

    return [
        {
            "name": atom.name,
            "class": type_name(atom.module),
            "module": registry_names.get(type_name(atom.module), atom.module.__name__),
            "streams": [
                {
                    "name": stream.name,
                    "type": type_name(stream.type),
                    "direction": stream.direction,
                    # the name it's wired under after .remappings(): streams sharing it are one topic
                    "wire": wire(atom, stream),
                    "topic": topic(atom, stream),
                }
                for stream in atom.streams
            ],
        }
        for atom in blueprint.active_blueprints
    ]


def solid_blueprint(blueprint: Any, picks: dict[str, str] | None = None) -> Any:
    """Resolve choices in the worker, where DimOS is installed."""
    # DimOS is optional in the gateway process.
    from dimos.core.coordination.blueprints import autoconnect

    composed = autoconnect(blueprint)
    # Before blueprint choices, autoconnect returned the concrete blueprint directly.
    return composed.solidify(choices=picks or {}) if hasattr(composed, "solidify") else composed


def blueprint_detail(name: str) -> dict[str, Any]:
    from dimos.robot.get_all_blueprints import get_by_name

    composed = get_by_name(name)
    blueprint = solid_blueprint(composed)
    modules = []
    for atom, entry in zip(
        blueprint.active_blueprints, blueprint_modules(blueprint, {}), strict=True
    ):
        doc = own_doc(atom.module)
        modules.append(
            {
                "name": atom.name,
                "class": type_name(atom.module),
                "doc": doc,
                "summary": doc.split("\n\n")[0].replace("\n", " ")[:300],
                "streams": entry["streams"],
                "rpcs": rpcs(atom.module),
                **source_of(atom.module),
            }
        )
    return {
        "name": name,
        **blueprint_source(name),
        "modules": modules,
        **composition_of(composed),
    }


def composition_of(composed: Any) -> dict[str, Any]:
    """The blueprint with no choice applied; nothing from a run's checkout whose gateway predates it."""
    try:
        from experimental.gateway.composition import composition
    except ImportError:
        return {}
    return {"composition": composition(composed)}


def choices(kind: Any) -> list[Any] | None:
    if isinstance(kind, type) and issubclass(kind, enum.Enum):
        return [jsonable(member.value) for member in kind]
    if typing.get_origin(kind) is typing.Literal:
        return [jsonable(option) for option in typing.get_args(kind)]
    return None


def field_schema(kind: Any) -> dict[str, Any] | None:
    from pydantic import BaseModel, TypeAdapter
    from pydantic.errors import PydanticUserError

    def has_model(annotation: Any) -> bool:
        if isinstance(annotation, type) and issubclass(annotation, BaseModel):
            return True
        return any(has_model(arg) for arg in typing.get_args(annotation))

    if has_model(kind):
        return None
    try:
        return TypeAdapter(kind).json_schema()
    except (PydanticUserError, TypeError, ValueError):
        return None


def json_safe(kind: Any, value: Any) -> bool:
    from pydantic import TypeAdapter
    from pydantic.errors import PydanticUserError

    try:
        json.dumps(TypeAdapter(kind).dump_python(value, mode="json"))
        return True
    except (PydanticUserError, TypeError, ValueError):
        return False


# here, not in launches.py: this file runs in a served checkout's python, where launches.py's dimos imports may not exist
def is_secret_name(path: str) -> bool:
    return any(
        name == "key"
        or name.endswith("_key")
        or any(word in name for word in ("secret", "token", "password", "passwd"))
        for name in path.lower().replace("-", "_").split(".")
    )


def secret_annotation(kind: Any, ancestors: frozenset[Any] = frozenset()) -> bool:
    """Whether a nested configuration type declares any secret field."""
    # Introspection runs against the served checkout's dependencies.
    from pydantic import BaseModel

    if isinstance(kind, type) and issubclass(kind, BaseModel):
        if kind in ancestors:
            return False
        return any(
            is_secret_name(name) or secret_annotation(field.annotation, ancestors | {kind})
            for name, field in kind.model_fields.items()
        )
    return any(secret_annotation(arg, ancestors) for arg in typing.get_args(kind))


def secret_value(value: Any) -> bool:
    """Whether a structured default or blueprint value contains secret keys."""
    from pydantic import BaseModel

    if isinstance(value, BaseModel):
        value = value.model_dump()
    if isinstance(value, dict):
        return any(is_secret_name(str(key)) or secret_value(item) for key, item in value.items())
    if isinstance(value, (list, tuple)):
        return any(secret_value(item) for item in value)
    return False


def field_args(
    fields: dict[str, Any], base: set[str], values: dict[str, Any] | None = None
) -> dict[str, dict[str, Any]]:
    """Each config field's type, default, description and choices, by name; `value` is what the blueprint itself sets."""
    args = {}
    values = values or {}
    for name, field in fields.items():
        required, kind = field.is_required(), field.annotation
        try:
            default = None if required else field.get_default(call_default_factory=True)
        except Exception:  # a default factory is the module's own code
            default = None
        default, default_assets = catalog_value(default)
        value, value_assets = catalog_value(values.get(name))
        entry = {
            "type": type_name(kind) if isinstance(kind, type) else str(kind).replace("typing.", ""),
            "default": jsonable(default),
            "description": field.description,
            "required": required,
            "secret": (
                is_secret_name(name)
                or secret_annotation(kind)
                or secret_value(default)
                or secret_value(value)
            ),
            "base": name in base,
        }
        options = choices(kind)
        if options is not None:
            entry["choices"] = options
        schema = field_schema(kind)
        effective, has_assets = (
            (value, value_assets) if name in values else (default, default_assets)
        )
        # Reposting a collection of asset names would turn untouched lazy references into local paths.
        entry["json_compatible"] = (
            schema is not None
            and (not has_assets or isinstance(effective, Path))
            and json_safe(kind, effective if default_assets else default)
        )
        if schema is not None:
            entry["schema"] = schema
        if name in values:
            entry["value"] = jsonable(value)
        args[name] = entry
    return args


def parser_schema(blueprint: Any) -> Any:
    """dimos run's own view of a blueprint's settings (a private method: dimos has no public one)."""
    from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser

    # TODO(core): BlueprintConfigParser should expose its schema publicly (it carries the parser's skip list)
    return BlueprintConfigParser(blueprint)._get_schema()


def settable(schema: Any, root: str) -> set[str]:
    """The fields `dimos run` takes a flag for under `root` (a module's name, or "g")."""
    return {target.path[0] for target in schema.targets if target.root == root}


def target_paths(schema: Any) -> dict[str, list[str]]:
    """Parser leaf paths by module name or `g`, preserving atomic collection fields."""
    paths: dict[str, list[str]] = {}
    for target in schema.targets:
        if target.section != "transport":
            paths.setdefault(target.root, []).append(".".join(target.path))
    return paths


def targets(name: str, request: dict[str, Any] | None = None) -> dict[str, Any]:
    from dimos.core.global_config import global_config
    from dimos.robot.get_all_blueprints import get_by_name

    request = request or {}
    # Match pre-command CLI flags before imports choose simulation/replay modules.
    global_config.update(
        **{key: value for key, value in (request.get("global") or {}).items() if value is not None}
    )
    return target_paths(parser_schema(solid_blueprint(get_by_name(name), request.get("choices"))))


def module_args(module: Any, values: dict[str, Any] | None = None) -> dict[str, dict[str, Any]]:
    from dimos.core.coordination.blueprints import Blueprint
    from dimos.core.module import ModuleConfig

    # Blueprint.create, not module.blueprint(): an override may require arguments (CollectionModule's input_types)
    schema = parser_schema(Blueprint.create(module))
    (only,) = schema.modules
    fields = only.config_cls.model_fields
    keep = settable(schema, only.atom.name)
    return field_args(
        {key: field for key, field in fields.items() if key in keep},
        set(ModuleConfig.model_fields),
        values,
    )


def config(name: str) -> dict[str, Any]:
    """A blueprint's config schema: the GlobalConfig and module fields `dimos run` takes flags for."""
    from dimos.core.global_config import GlobalConfig
    from dimos.core.module import ModuleConfig
    from dimos.robot.get_all_blueprints import get_by_name

    schema = parser_schema(solid_blueprint(get_by_name(name)))
    modules: dict[str, Any] = {}
    for module in schema.modules:
        atom = module.atom
        entry: dict[str, Any] = {"class": type_name(atom.module)}
        try:
            keep = settable(schema, atom.name)
            fields = {
                key: field for key, field in module.config_cls.model_fields.items() if key in keep
            }
            entry["args"] = field_args(fields, set(ModuleConfig.model_fields), dict(atom.kwargs))
        except Exception as error:  # a module's config class is its own code
            entry["args"] = {}
            entry["error"] = f"{type(error).__name__}: {error}"
        modules[atom.name] = entry
    keep = settable(schema, "g")
    return {
        "name": name,
        "global": field_args(
            {key: field for key, field in GlobalConfig.model_fields.items() if key in keep}, set()
        ),
        "modules": modules,
    }


def module_class(name: str) -> tuple[str, Any]:
    """A module by registry name or class path, as (its name in the scan, class)."""
    from dimos.robot.all_blueprints import all_modules

    path = all_modules.get(name, name)
    module_path, _, attribute = path.rpartition(".")
    if not module_path:
        raise KeyError(f"no module {name}")
    cls = getattr(importlib.import_module(module_path), attribute)
    return next(
        (registry_name for registry_name, class_path in all_modules.items() if class_path == path),
        attribute,
    ), cls


def blueprint_graph(name: str, request: Any) -> dict[str, Any]:
    """The modules `request`'s picks resolve to (defaults for the rest)."""
    from dimos.robot.get_all_blueprints import get_by_name
    from experimental.gateway import choices

    request = request if isinstance(request, dict) else {}
    composed = get_by_name(name)
    tree = choices.describe(name, composed)
    try:
        return choices.graph(composed, tree, request.get("picks"))
    except choices.ChoicesError as error:
        # a pick the tree refuses is the asker's mistake, told apart from a failed import
        return {"refused": str(error)}


def module(name: str) -> dict[str, Any]:
    registry, cls = module_class(name)
    record = module_record(registry, cls)
    build = native_build(cls)
    return {
        **{key: value for key, value in record.items() if key != "kind"},
        **source_of(cls),
        **({"build": build} if build is not None else {}),
    }


def config_defaults(cls: Any) -> Any:
    """Its config class with only its defaults: for reading them, not validated (a required field stays unset)."""
    return typing.get_type_hints(cls)["config"].model_construct()


def native_build(cls: Any) -> dict[str, Any] | None:
    """A NativeModule's default build command, the binary it runs (resolved as NativeModule does) and whether one is there."""
    if not any(type_name(base) == "dimos.core.native_module.NativeModule" for base in cls.__mro__):
        return None
    config = config_defaults(cls)
    # an install's prebuilt binary, which resolve_paths refuses while it's missing
    prebuilt = config.prebuilt_executable()
    cwd, executable = (
        (str(prebuilt.parent), str(prebuilt)) if prebuilt is not None else config.resolve_paths()
    )
    return {
        "command": config.build_command,
        "cwd": cwd,
        "executable": executable,
        "built": Path(executable).is_file(),
    }


def base_hardware_files(cls: Any) -> Any:
    """A HardwareModule's default USD (with its default usd_hashes) as it provides it: root.usda and files/<path>, un-namespaced."""
    from dimos.hardware.hardware_files import HardwareFiles
    from dimos.utils.usd_utils.assets import resolve_usd_assets

    config = config_defaults(cls)
    if getattr(config, "usd", None) is None:
        raise ValueError(f"{type_name(cls)} has no default USD")
    usd = config.usd.with_hashes(config.usd_hashes) if config.usd_hashes else config.usd
    source = usd.source_path
    return HardwareFiles(
        resolve_usd_assets(usd.usd, str(source.absolute().parent) if source else "")
    )


def base_usd(name: str) -> dict[str, Any]:
    from dimos.hardware.hardware_files import FILES, HARDWARE_USD

    files = base_hardware_files(module_class(name)[1])
    return {"usd": files.reply(HARDWARE_USD).data.decode(), "filesDir": FILES}


def hardware_files(name: str, *paths: str) -> dict[str, Any]:
    """Files the default USD names, by the names they have there; None for any other (HardwareFiles serves only its own)."""
    files = base_hardware_files(module_class(name)[1])
    replies = {path: files.reply(path).data for path in paths}
    return {
        "files": {
            path: base64.b64encode(data).decode() if data else None
            for path, data in replies.items()
        }
    }


def module_config(name: str) -> dict[str, Any]:
    registry, cls = module_class(name)
    return {"name": registry, "class": type_name(cls), "args": module_args(cls)}


def entry_point_names() -> dict[str, list[str]]:
    """Installed entry-point blueprints by the name people run, each with the registry names it also has ({dimos-m20.m20: [m20]}); a module's entry point is left out, the registry lists it."""
    from dimos.robot.all_blueprints import all_blueprints, all_modules
    from dimos.robot.external_blueprints import list_external_blueprints

    registered: dict[str, list[str]] = {}
    for name, ref in all_blueprints.items():
        registered.setdefault(ref.replace(":", "."), []).append(name)
    modules = {ref.replace(":", ".") for ref in all_modules.values()}
    return {
        entry.qualified_name: registered.get(entry.target.replace(":", "."), [])
        for entry in list_external_blueprints()
        if entry.target.replace(":", ".") not in modules
    }


def entry_point_target(name: str) -> str:
    """An installed entry-point blueprint's module:attribute ("" for any other name)."""
    from dimos.robot.external_blueprints import list_external_blueprints

    return next(
        (entry.target for entry in list_external_blueprints() if entry.qualified_name == name), ""
    )


def unregistered_external_names() -> list[str]:
    """Installed entry-point blueprints the in-repo registry doesn't also name."""
    return [name for name, aliases in entry_point_names().items() if not aliases]


def blueprint_list() -> dict[str, Any]:
    """Every blueprint once: a dimos/packages one, in the registry too, by its entry-point name with its registry name as an alias."""
    from dimos.robot.all_blueprints import all_blueprints

    external = entry_point_names()
    aliased = {alias for aliases in external.values() for alias in aliases}
    builtin = [{"name": name, "kind": "builtin", "aliases": []} for name in all_blueprints]
    builtin = [entry for entry in builtin if entry["name"] not in aliased] + [
        {"name": name, "kind": "builtin", "aliases": aliases}
        for name, aliases in external.items()
        if aliases
    ]
    return {
        "blueprints": sorted(builtin, key=lambda entry: entry["name"])
        + [
            {"name": name, "kind": "external", "aliases": []}
            for name in unregistered_external_names()
        ]
    }


def missing_module(error: BaseException) -> str | None:
    seen: BaseException | None = error
    while seen is not None:
        if isinstance(seen, ModuleNotFoundError) and seen.name:
            return seen.name.split(".")[0]
        seen = seen.__cause__ or seen.__context__
    return None


def traits(cls: Any) -> list[str]:
    """The traits a native launch line names for this class (each base defining native_launch_section, most basic first; Rust ``X_MODULE`` for ``XModule``), the same for a Python module."""
    return [
        base.__name__.removesuffix("Module").lower()
        for base in reversed(cls.__mro__)
        if "native_launch_section" in vars(base)
    ]


def module_record(name: str, cls: Any) -> dict[str, Any]:
    from dimos.core.coordination.blueprints import BlueprintAtom

    streams = list(BlueprintAtom.create(cls, {}).streams)
    return {
        "kind": "module",
        "name": name,
        "class": type_name(cls),
        "doc": first_line(cls),
        "traits": traits(cls),
        "inputs": [
            {"name": stream.name, "type": stream.type.__name__}
            for stream in streams
            if stream.direction != "out"
        ],
        "outputs": [
            {"name": stream.name, "type": stream.type.__name__}
            for stream in streams
            if stream.direction != "in"
        ],
        "rpcs": rpcs(cls),
    }


def scan(request: Any) -> dict[str, Any]:
    from dimos.robot.all_blueprints import all_blueprints, all_modules
    from dimos.robot.get_all_blueprints import OptionalDependencyError, get_by_name, load_blueprint
    from experimental.gateway import choices

    request = request if isinstance(request, dict) else {}
    registry_names = {path: name for name, path in all_modules.items()}
    known = set(request.get("known") or [])
    names = request.get("blueprints")
    if names is None:
        names = [entry["name"] for entry in blueprint_list()["blueprints"]]
        emit({"kind": "names", "blueprints": names, "modules": sorted(all_modules)})
    per_file = Counter(path.split(":")[0] for path in all_blueprints.values())
    # a dimos/packages blueprint is read through its registry name (dimos-m20.m20 -> m20)
    registry_name = {name: aliases[0] for name, aliases in entry_point_names().items() if aliases}

    def seen(name: str, cls: Any) -> None:
        if type_name(cls) not in known:
            known.add(type_name(cls))
            try:
                emit(module_record(name, cls))
            except Exception as error:
                emit({"kind": "error", "error": f"module {name}: {type(error).__name__}: {error}"})

    for name in names:
        emit({"kind": "start", "name": name})
        ref = all_blueprints.get(registry_name.get(name, name))
        record: dict[str, Any] = {
            "kind": "blueprint",
            "name": name,
            "ref": ref,
            "builtin": ref is not None,
        }
        try:
            composed = (
                load_blueprint(registry_name.get(name, name))
                if ref is not None
                else get_by_name(name)
            )
            blueprint = solid_blueprint(composed)
            tree = choices.describe(name, composed)
            file = ref.split(":")[0] if ref else None
            doc = first_line(importlib.import_module(file)) if file and per_file[file] == 1 else ""
            modules = blueprint_modules(blueprint, registry_names)
            emit(
                {
                    **record,
                    "importable": True,
                    "optional_dependency": False,
                    "import_error": None,
                    "missing_module": None,
                    "modules": modules,
                    "choices": tree["choices"],
                    "doc": doc,
                }
            )
            # every option's modules, so the catalog has the ones only a non-default pick runs
            for atom in [*blueprint.active_blueprints, *choices.every_atom(composed)]:
                seen(registry_names.get(type_name(atom.module), atom.module.__name__), atom.module)
        except BaseException as error:
            emit(
                {
                    **record,
                    "importable": False,
                    "optional_dependency": isinstance(error, OptionalDependencyError),
                    "import_error": f"{type(error).__name__}: {error}",
                    "missing_module": missing_module(error),
                    "modules": [],
                    "choices": [],
                    "doc": "",
                }
            )
    for name in request.get("modules", sorted(all_modules)):
        if all_modules.get(name) in known:
            continue
        emit({"kind": "start", "name": f"module:{name}"})
        try:
            path, _, attribute = all_modules[name].rpartition(".")
            seen(name, getattr(importlib.import_module(path), attribute))
        except BaseException as error:
            emit({"kind": "error", "error": f"module {name}: {type(error).__name__}: {error}"})
    return {"kind": "end"}


def packages() -> dict[str, Any]:
    from importlib.metadata import PackageNotFoundError, distributions, metadata, requires

    from packaging.markers import default_environment
    from packaging.utils import canonicalize_name

    found = {
        canonicalize_name(distribution.metadata["Name"]): distribution.version
        for distribution in distributions()
        if distribution.metadata["Name"]
    }
    try:
        dimos_requires, dimos_extras = (
            requires("dimos") or [],
            metadata("dimos").get_all("Provides-Extra") or [],
        )
    except PackageNotFoundError:
        dimos_requires, dimos_extras = [], []
    return {
        "python": sys.executable,
        "environment": dict(default_environment()),
        "packages": found,
        "dimos_requires": dimos_requires,
        "dimos_extras": dimos_extras,
    }


class _ValidatedError(Exception):
    """Raised where `dimos run` has checked the whole command and would start the run."""


def validate_launch(request: dict[str, Any]) -> dict[str, Any]:
    """Run the checkout's own `dimos run` on a launch's argv up to the start; `rejected` is its refusal."""
    # this child serves one request, so the launch environment can go in before the CLI loads .env
    os.environ.update(request["env"])
    from dimos.cli.dimos import main, normalize_argv
    from dimos.core import run_registry

    def validated() -> int:
        raise _ValidatedError

    # run() calls cleanup_stale once every check has passed, before it registers or spawns anything
    run_registry.cleanup_stale = validated
    output = io.StringIO()
    try:
        with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            main(normalize_argv(["dimos", *request["argv"]])[1:], prog_name="dimos")
    except _ValidatedError:
        return {}
    except SystemExit as exit_:
        if not exit_.code:
            return {"rejected": "dimos run finished without reaching its start"}
        lines = [line for line in output.getvalue().splitlines() if line.strip()]
        error = next((line for line in reversed(lines) if line.startswith("Error")), None)
        return {"rejected": error or (lines[-1] if lines else f"dimos run exited {exit_.code}")}
    return {"rejected": "dimos run finished without reaching its start"}


def main(argv: list[str]) -> None:
    request = json.loads(sys.stdin.read() or "null")
    commands: dict[str, Callable[..., dict[str, Any]]] = {
        "blueprint": blueprint_detail,
        "graph": blueprint_graph,
        "source": lambda name: {"name": name, **blueprint_source(name)},
        "config": config,
        "targets": targets,
        "validate_launch": validate_launch,
        "module": module,
        "module_config": module_config,
        "base_usd": base_usd,
        "hardware_files": hardware_files,
        "list": blueprint_list,
        "packages": packages,
        "scan": scan,
    }
    try:
        command = commands[argv[0]]
        result = (
            command(*argv[1:], request)
            if argv[0] in {"scan", "targets", "validate_launch", "graph"}
            else command(*argv[1:])
        )
    except Exception as error:
        result = {"error": f"{type(error).__name__}: {error}"}
    emit(result)


if __name__ == "__main__":
    main(sys.argv[1:])
