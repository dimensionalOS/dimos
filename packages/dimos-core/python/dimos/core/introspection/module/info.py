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

"""Module introspection data structures."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum
import inspect
import types
from typing import (
    TYPE_CHECKING,
    Annotated,
    Any,
    Literal,
    NamedTuple,
    Union,
    get_args,
    get_origin,
)

if TYPE_CHECKING:
    from dimos.core.stream import StreamDirection, TransportSpec

# Internal RPCs to hide from io() output
# Every module has these; io() shows what a module adds.
INTERNAL_RPCS = {
    "build",
    "dynamic_skills",
    "get_rpc_signatures",
    "get_skills",
    "get_stream_descriptors",
    "peek_stream",
    "set_module_ref",
    "set_transport",
    "skills",
    "start",
    "stop",
    "_io_instance",
}


class StreamDescriptor(NamedTuple):
    """Wire metadata plus the message type and transport of one stream.

    ``transport`` is a description, not a live transport: descriptors cross process
    boundaries for inspection, and decoding one must not open sockets. Whoever needs
    the transport calls ``transport.build()``.
    """

    module: str
    name: str
    direction: StreamDirection
    type_name: str
    channel: str
    type: type
    transport: TransportSpec


@dataclass
class StreamInfo:
    """Information about a module stream (input or output)."""

    name: str
    type_name: str
    module_name: str | None = None
    direction: StreamDirection | None = None
    channel: str | None = None


@dataclass(frozen=True)
class ChoicesFrom:
    """A read-only, zero-argument method supplying a parameter's finite choices.

    Use in ``Annotated``. The provider returns a list of values or a label-to-value
    mapping. Introspection reports its name; it never invokes the provider itself.
    """

    method: str


@dataclass
class ParamInfo:
    """Information about an RPC parameter."""

    name: str
    type_name: str | None = None
    default: str | None = None
    kind: str | None = None
    # The type itself for a plain type or a message class, else object.
    annotation: type[Any] | None = object
    choices: list[Any] | None = None
    choices_from: str | None = None

    def __repr__(self) -> str:
        value = self.name
        if self.type_name is not None:
            value += f": {self.type_name}"
        if self.default is not None:
            value += f" = {self.default}"
        return value


@dataclass
class RpcInfo:
    """Information about an RPC method."""

    name: str
    params: list[ParamInfo] = field(default_factory=list)
    return_type: str | None = None
    module_name: str | None = None
    documentation: str | None = None
    signature: str | None = None
    # Same rule as ParamInfo.annotation.
    return_annotation: type[Any] | None = object

    def __repr__(self) -> str:
        prefix = f"{self.module_name}." if self.module_name else ""
        parameters = ", ".join(repr(param) for param in self.params)
        returns = f" -> {self.return_type}" if self.return_type is not None else ""
        return f"<RPC {prefix}{self.name}({parameters}){returns}>"


@dataclass
class SkillInfo:
    """Information about a skill."""

    name: str
    stream: str | None = None  # None means "none"
    reducer: str | None = None  # None means "latest"
    output: str | None = None  # None means "standard"


@dataclass
class ModuleInfo:
    """Extracted information about a module's IO interface."""

    name: str
    inputs: list[StreamInfo] = field(default_factory=list)
    outputs: list[StreamInfo] = field(default_factory=list)
    rpcs: list[RpcInfo] = field(default_factory=list)
    skills: list[SkillInfo] = field(default_factory=list)
    instance_name: str | None = None
    class_name: str | None = None
    qualified_path: str | None = None
    documentation: str | None = None
    shell_helper: str | None = None

    def __repr__(self) -> str:
        instance_name = self.instance_name or self.name
        class_name = self.class_name or self.name
        return f"<Module {instance_name} ({class_name}), rpcs={len(self.rpcs)}>"


def _resolved_hints(fn: Callable) -> dict[str, Any]:  # type: ignore[type-arg]
    """The type hints of a callable, without any that cannot be resolved."""
    try:
        # get_type_hints on 3.10 adds Optional to every argument defaulting to None.
        # Introspection must describe the declared annotation, including Annotated metadata.
        return inspect.get_annotations(fn, eval_str=True)
    except Exception:
        pass
    # One hint failed, so resolve each alone.
    target = inspect.unwrap(fn)
    namespace = getattr(target, "__globals__", {})
    hints: dict[str, object] = {}
    for name, annotation in getattr(target, "__annotations__", {}).items():
        try:
            hints[name] = eval(annotation, namespace) if isinstance(annotation, str) else annotation
        except Exception:
            continue
    return hints


def _portable(annotation: object) -> type[Any] | None:
    """Keep a plain type or a message class. Anything else becomes object."""
    if annotation is None or annotation is type(None):
        return None
    if isinstance(annotation, type) and (
        any(annotation is plain for plain in (bool, int, float, str))
        or callable(getattr(annotation, "lcm_encode", None))
    ):
        return annotation
    return object


def extract_rpc_info(fn: Callable) -> RpcInfo:  # type: ignore[type-arg]
    """Extract RPC information from a callable."""
    sig = inspect.signature(fn)
    hints = _resolved_hints(fn)
    params = []

    for pname, p in sig.parameters.items():
        if pname == "self":
            continue
        annotation = hints.get(pname, p.annotation)
        choice_source = None
        if get_origin(annotation) is Annotated:
            annotation, *metadata = get_args(annotation)
            choice_source = next(
                (item.method for item in metadata if isinstance(item, ChoicesFrom)), None
            )
        type_name = None
        if annotation != inspect.Parameter.empty:
            type_name = (
                str(annotation).removeprefix("typing.")
                if get_origin(annotation) is not None
                else getattr(annotation, "__name__", str(annotation))
            )
        default = None
        if p.default != inspect.Parameter.empty:
            default = str(p.default)
        params.append(
            ParamInfo(
                name=pname,
                type_name=type_name,
                default=default,
                kind=p.kind.name,
                annotation=_portable(annotation),
                choices=finite_choices(annotation),
                choices_from=choice_source,
            )
        )

    return_type = None
    if sig.return_annotation != inspect.Signature.empty:
        return_type = getattr(sig.return_annotation, "__name__", str(sig.return_annotation))

    return RpcInfo(
        name=fn.__name__,
        params=params,
        return_type=return_type,
        documentation=inspect.getdoc(fn),
        signature=str(sig),
        return_annotation=_portable(hints.get("return", object)),
    )


def finite_choices(annotation: Any) -> list[Any] | None:
    """Literal/Enum values, including nullable unions only when every branch is finite."""
    if get_origin(annotation) is Annotated:
        return finite_choices(get_args(annotation)[0])
    if get_origin(annotation) is Literal:
        return [value.value if isinstance(value, Enum) else value for value in get_args(annotation)]
    if isinstance(annotation, type) and issubclass(annotation, Enum):
        return [member.value for member in annotation]
    if annotation is type(None):
        return [None]
    if get_origin(annotation) in (Union, types.UnionType):
        groups = [
            [True, False] if arg is bool else finite_choices(arg) for arg in get_args(annotation)
        ]
        if all(group is not None for group in groups):
            return list(
                dict.fromkeys(value for group in groups if group is not None for value in group)
            )
    return None


def describe_parameters(fn: Callable) -> list[dict[str, Any]]:  # type: ignore[type-arg]
    """JSON-compatible parameter metadata shared by RPC and task form renderers."""
    sig = inspect.signature(fn)
    return [
        {
            "name": p.name,
            "type": p.type_name,
            "default": None
            if sig.parameters[p.name].default is inspect.Parameter.empty
            else repr(sig.parameters[p.name].default),
            "required": sig.parameters[p.name].default is inspect.Parameter.empty,
            "choices": p.choices,
            **({"choices_from": p.choices_from} if p.choices_from else {}),
        }
        for p in extract_rpc_info(fn).params
        if p.name != "cls"
    ]


def extract_skill_info(fn: Callable) -> SkillInfo:  # type: ignore[type-arg]
    """Extract skill information from a skill-decorated callable."""
    cfg = fn._skill_config  # type: ignore[attr-defined]

    stream = cfg.stream.name if cfg.stream.name != "none" else None
    reducer_name = getattr(cfg.reducer, "__name__", str(cfg.reducer))
    reducer = reducer_name if reducer_name != "latest" else None
    output = cfg.output.name if cfg.output.name != "standard" else None

    return SkillInfo(name=fn.__name__, stream=stream, reducer=reducer, output=output)


def extract_module_info(
    name: str,
    inputs: dict[str, Any],
    outputs: dict[str, Any],
    rpcs: dict[str, Callable],  # type: ignore[type-arg]
) -> ModuleInfo:
    """Extract module information into a ModuleInfo structure.

    Args:
        name: Module class name.
        inputs: Dict of input stream name -> stream object or formatted string.
        outputs: Dict of output stream name -> stream object or formatted string.
        rpcs: Dict of RPC method name -> callable.

    Returns:
        ModuleInfo with extracted data.
    """

    # Extract stream info
    def stream_info(stream: Any, stream_name: str) -> StreamInfo:
        if isinstance(stream, str):
            # Pre-formatted string like "name: Type" - parse it
            # Strip ANSI codes for parsing
            import re

            clean = re.sub(r"\x1b\[[0-9;]*m", "", stream)
            if ": " in clean:
                parts = clean.split(": ", 1)
                return StreamInfo(name=parts[0], type_name=parts[1])
            return StreamInfo(name=stream_name, type_name=clean)
        # Instance stream object
        return StreamInfo(name=stream.name, type_name=stream.type.__name__)

    input_infos = [stream_info(s, n) for n, s in inputs.items()]
    output_infos = [stream_info(s, n) for n, s in outputs.items()]

    # Separate skills from regular RPCs, filtering internal ones
    rpc_infos = []
    skill_infos = []

    for rpc_name, rpc_fn in rpcs.items():
        if rpc_name in INTERNAL_RPCS:
            continue
        if hasattr(rpc_fn, "_skill_config"):
            skill_infos.append(extract_skill_info(rpc_fn))
        else:
            rpc_infos.append(extract_rpc_info(rpc_fn))

    return ModuleInfo(
        name=name,
        inputs=input_infos,
        outputs=output_infos,
        rpcs=rpc_infos,
        skills=skill_infos,
    )
