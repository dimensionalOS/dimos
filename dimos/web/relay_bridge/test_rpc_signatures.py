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

"""Almost every @rpc and @skill of the built-in modules is callable from a page as written.

The few that are not need a live object, take *args or return a generator. A
new method that fails here has a parameter type the page codec does not know:
teach rpc_codec.py the type, or, when a page could never hold such a value, add
it to LIVE_OBJECTS.
"""

from collections.abc import Callable
import dataclasses
import importlib
import inspect
import sys
import typing
from typing import Any

import numpy as np
from pydantic import BaseModel
import pytest

from dimos.robot.all_blueprints import all_modules
from dimos.web.lcm_codec import schema_class_for
from dimos.web.relay_bridge.rpc_codec import WireError, converter, resolved_annotations

# Objects that only exist inside the robot's processes: the proxy of a running
# module, a transport bound to a bus, a control task the coordinator ticks.
LIVE_OBJECTS = {"RPCClient", "Transport", "ControlTask"}


def has_lcm_schema(tp: type) -> bool:
    try:
        schema_class_for(tp)
    except ValueError:
        return False
    return True


def field_types(tp: type) -> dict[str, Any]:
    """The types a page value for class `tp` is built from, by field."""
    if has_lcm_schema(tp):
        return {}  # built from the schema's own fields
    if dataclasses.is_dataclass(tp):
        return {f.name: resolved_annotations(tp).get(f.name) for f in dataclasses.fields(tp)}
    if typing.is_typeddict(tp):
        return {name: resolved_annotations(tp).get(name) for name in tp.__annotations__}
    if issubclass(tp, BaseModel):
        return {name: field.annotation for name, field in tp.model_fields.items()}
    if isinstance(getattr(tp, "msg_name", None), str):
        return resolved_annotations(tp.__init__)
    return {}


def refused_types(annotation: Any, seen: set[Any]) -> set[str]:
    """The names of the types inside `annotation` that no page value can become,
    down through the fields of the records it names."""
    if annotation is None:
        return {"unresolved"}
    names: set[str] = set()
    if typing.get_origin(annotation) is not np.ndarray:  # its arguments describe a dtype
        for inner in typing.get_args(annotation):
            if isinstance(inner, type) or typing.get_origin(inner) is not None:
                names |= refused_types(inner, seen)
    try:
        converter(annotation)(object(), "value")
    except WireError as refusal:
        if "a page cannot send a value of type" in str(refusal):
            names.add(str(refusal).rsplit(" ", 1)[-1])
    if isinstance(annotation, type) and annotation not in seen:
        seen.add(annotation)
        for inner in field_types(annotation).values():
            names |= refused_types(inner, seen)
    return names


def blockers(fn: Callable[..., Any]) -> set[str]:
    """Why a page cannot call `fn`: empty when it can."""
    found: set[str] = set()
    if inspect.isgeneratorfunction(inspect.unwrap(fn)):
        found.add("a generator")
    hints = resolved_annotations(fn)
    for parameter in list(inspect.signature(fn).parameters.values())[1:]:
        if parameter.kind in (parameter.VAR_POSITIONAL, parameter.VAR_KEYWORD):
            found.add("*args")
        elif parameter.name in hints:
            found |= refused_types(hints[parameter.name], set())
        elif parameter.annotation is not parameter.empty:
            found.add(f"unresolved {parameter.annotation}")
    return found


def test_only_live_objects_generators_and_varargs_are_not_callable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # gstreamer_camera.py puts the system's packages first on sys.path when it is imported.
    monkeypatch.setattr(sys, "path", list(sys.path))
    definitions: dict[str, set[str]] = {}
    for path in all_modules.values():
        module_path, _, class_name = path.rpartition(".")
        try:
            cls = getattr(importlib.import_module(module_path), class_name)
        except (ImportError, ValueError):
            # Behind an optional dependency that is not installed. gi raises ValueError
            # for a GStreamer without its typelib.
            continue
        # Every definition a registered module has or inherits, overridden ones too.
        for base in cls.__mro__:
            for fn in vars(base).values():
                if hasattr(fn, "__rpc__"):
                    target = inspect.unwrap(fn)
                    definitions[f"{target.__module__}.{target.__qualname__}"] = blockers(fn)

    blocked = {name: why for name, why in definitions.items() if why}
    explained = LIVE_OBJECTS | {"*args", "a generator"}
    unexplained = {name: why - explained for name, why in blocked.items() if why - explained}
    assert unexplained == {}
    # "Almost all": a few hundred definitions, a handful of exceptions.
    assert len(definitions) > 400
    assert len(blocked) < 0.04 * len(definitions), sorted(blocked)
