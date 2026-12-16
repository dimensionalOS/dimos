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

"""Values that cross between a web page and module RPCs (docs/web/rpc.md).

A page sends and receives plain data as CBOR: null, booleans, numbers,
strings, bytes, lists, string-keyed maps and numeric arrays. The page never
names a type. `binder` builds each argument from that data by walking
the annotation of the parameter it is for, so the only classes ever
constructed are the ones a method's own signature names. `to_wire` is the
reverse walk for a result, driven by the value.

A message type travels as the fields of its LCM schema (a hand-written one as
the parameters of its constructor), a dataclass, pydantic model or TypedDict
as a map of its fields, an Enum as its value, a NumPy array as a typed array
(with its shape when it has more than one dimension).
"""

from __future__ import annotations

import ast
from collections import ChainMap
from collections.abc import (
    Callable,
    Collection,
    Iterable,
    Mapping,
    MutableMapping,
    MutableSequence,
    Sequence,
    Set as AbstractSet,
)
import dataclasses
import enum
import functools
import importlib
import inspect
import pathlib
import sys
import time
import types
import typing
from typing import Any, NoReturn

import cbor2
from cbor2 import CBORTag
import numpy as np
from numpy.typing import ArrayLike
from pydantic import BaseModel, ValidationError

from dimos.core.introspection.module.info import ParamInfo, RpcInfo
from dimos.protocol.rpc.spec import NoAnswerError, WebRpcCall
from dimos.web.lcm_codec import LCM_PRIMITIVES, schema_class_for

Converter = Callable[[Any, str], Any]


class WireError(ValueError):
    """A value does not fit the type it is for. The message names where."""


# RFC 8746 typed arrays, little endian (what every browser platform uses).
_ARRAY_TAGS = {
    64: "u1",
    69: "<u2",
    70: "<u4",
    71: "<u8",
    72: "i1",
    77: "<i2",
    78: "<i4",
    79: "<i8",
    85: "<f4",
    86: "<f8",
}
_TAG_OF_DTYPE: dict[np.dtype[Any], int] = {
    np.dtype(dtype): tag for tag, dtype in _ARRAY_TAGS.items()
}
# Arrays a browser has no typed array for are widened.
_WIDENED: dict[np.dtype[Any], np.dtype[Any]] = {
    np.dtype(np.bool_): np.dtype(np.uint8),
    np.dtype(np.float16): np.dtype(np.float32),
}

# The tags cbor2 decodes into objects of its own choosing (datetime, Decimal,
# regex, set, shared references). A page sends plain data, so all are refused.
# fmt: off
_CBOR2_TAGS = (
    0, 1, 2, 3, 4, 5, 25, 28, 29, 30, 35, 36, 37, 52, 54, 100, 256, 258, 260, 261, 1004, 43000,
    55799,
)
# fmt: on


def _reject_tag(value: Any, _immutable: bool) -> NoReturn:
    raise cbor2.CBORDecodeError("only typed array tags are accepted")


def _array_decoder(dtype: str) -> Callable[[Any, bool], Any]:
    def decode(value: Any, _immutable: bool) -> Any:
        if not isinstance(value, bytes):
            raise cbor2.CBORDecodeError("a typed array needs a byte string")
        try:
            return np.frombuffer(value, dtype=dtype)
        except ValueError as e:
            raise cbor2.CBORDecodeError(str(e)) from e

    return decode


_DECODERS: dict[int, Callable[[Any, bool], Any]] = {
    **dict.fromkeys(_CBOR2_TAGS, _reject_tag),
    **{tag: _array_decoder(dtype) for tag, dtype in _ARRAY_TAGS.items()},
}


def loads(data: bytes) -> Any:
    """Decode a page's CBOR into plain data. Raises `WireError` on anything else."""
    try:
        return cbor2.loads(
            data,
            semantic_decoders=_DECODERS,
            tag_hook=_reject_tag,
            allow_indefinite=False,
            allow_duplicate_keys=False,
        )
    except (cbor2.CBORDecodeError, RecursionError) as e:
        raise WireError(f"not valid CBOR data: {e}") from e


def dumps(value: Any) -> bytes:
    """Encode a result for a page. Raises `WireError` for a value that cannot cross."""
    try:
        return cbor2.dumps(to_wire(value))
    except RecursionError as e:
        raise WireError("the value nests too deeply or refers to itself") from e


def _kind(value: Any) -> str:
    if value is None:
        return "null"
    for kind, name in (
        (bool, "a boolean"),
        (int, "an integer"),
        (float, "a number"),
        (str, "a string"),
        (bytes, "bytes"),
        (list, "a list"),
        (dict, "an object"),
        (np.ndarray, "an array"),
    ):
        if isinstance(value, kind):
            return name
    return type(value).__name__


def _fail(path: str, expected: str, value: Any) -> NoReturn:
    raise WireError(f"{path}: expected {expected}, got {_kind(value)}")


class _LateNames(dict[str, Any]):
    """The names a module imports under `if TYPE_CHECKING:`, each imported for
    real the first time an annotation names it."""

    def __init__(self, sources: dict[str, tuple[str, str]]) -> None:
        super().__init__()
        self._sources = sources

    def __missing__(self, name: str) -> Any:
        module, attribute = self._sources[name]
        self[name] = value = getattr(importlib.import_module(module), attribute)
        return value


@functools.cache
def _late_names(module_name: str) -> _LateNames:
    sources: dict[str, tuple[str, str]] = {}
    try:
        body = ast.parse(inspect.getsource(sys.modules[module_name])).body
    except (KeyError, OSError, TypeError):  # a module without Python source
        body = []
    for node in body:
        if isinstance(node, ast.If) and ast.unparse(node.test).endswith("TYPE_CHECKING"):
            for statement in node.body:
                if (
                    isinstance(statement, ast.ImportFrom)
                    and statement.module
                    and not statement.level
                ):
                    for alias in statement.names:
                        sources[alias.asname or alias.name] = (statement.module, alias.name)
    return _LateNames(sources)


def resolved_annotations(obj: Any) -> dict[str, Any]:
    """The annotations of a function or a class, as types.

    A type its module imports for type checkers only is imported for real: a
    call between modules never needs it, a call built from page data does. An
    annotation that still cannot be resolved is left out.
    """
    owners = obj.__mro__[:-1] if isinstance(obj, type) else (inspect.unwrap(obj),)
    late = ChainMap(*(_late_names(owner.__module__) for owner in owners))
    try:
        return typing.get_type_hints(obj, localns=late)
    except Exception:  # whatever evaluating someone's annotation raises
        pass
    hints: dict[str, Any] = {}
    for owner in reversed(owners):
        own = (
            vars(owner).get("__annotations__", {})
            if isinstance(owner, type)
            else owner.__annotations__
        )
        for name, annotation in own.items():
            if not isinstance(annotation, str):
                hints[name] = annotation
                continue
            try:
                hints[name] = eval(annotation, vars(sys.modules[owner.__module__]), late)
            except Exception:
                hints.pop(name, None)
    return hints


_class_annotations: Callable[[Any], dict[str, Any]] = functools.cache(resolved_annotations)


def _find_generated_class(tp: Any) -> Any:
    """The generated LCM class holding the schema of message type `tp`, or None."""
    if not callable(getattr(tp, "lcm_encode", None)):
        return None
    try:
        return schema_class_for(tp)
    except ValueError:
        return None  # a hand-written message: another rule applies


# Typed by hand: mypy does not take a class as the cache's hashable argument.
_generated_class: Callable[[Any], Any] = functools.cache(_find_generated_class)


def _is_plain_message(tp: Any) -> bool:
    """A hand-written message class: it travels as the parameters of its constructor."""
    return isinstance(getattr(tp, "msg_name", None), str)


def _find_init_names(tp: Any) -> list[str]:
    return list(inspect.signature(tp.__init__).parameters)[1:]


_init_names: Callable[[Any], list[str]] = functools.cache(_find_init_names)


def to_wire(value: Any) -> Any:
    """Plain data for `value`: what `cbor2.dumps` encodes and a page reads."""
    t = type(value)
    if t in (type(None), bool, float, str, bytes):
        return value
    if t is int:
        if not -(2**63) <= value < 2**64:
            raise WireError(f"the integer {value} does not fit 64 bits")
        return value
    if t in (list, tuple, set, frozenset):
        return [to_wire(item) for item in value]
    if isinstance(value, Mapping):
        out = {}
        for key, item in value.items():
            key = to_wire(key)
            out[key if isinstance(key, str) else str(key)] = to_wire(item)
        return out
    if isinstance(value, enum.Enum):
        return to_wire(value.value)
    if isinstance(value, np.ndarray):
        return _array_to_wire(value)
    if isinstance(value, np.generic):
        return to_wire(value.item())
    generated = _generated_class(t)
    if generated is not None:
        return _lcm_to_wire(generated.lcm_decode(value.lcm_encode()))
    if dataclasses.is_dataclass(value):
        if isinstance(value, (RpcInfo, ParamInfo)):
            # The page uses type_name and return_type. The annotations are Python classes.
            return {
                f.name: to_wire(getattr(value, f.name))
                for f in dataclasses.fields(value)
                if f.name not in ("annotation", "return_annotation")
            }
        return {f.name: to_wire(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, BaseModel):
        return {name: to_wire(getattr(value, name)) for name in t.model_fields}
    if _is_plain_message(t):
        return {name: to_wire(getattr(value, name)) for name in _init_names(t)}
    if isinstance(value, pathlib.PurePath):
        return str(value)
    for base in (str, int, float):  # a subclass, such as a str used as an id type
        if isinstance(value, base):
            return to_wire(base(value))
    if isinstance(value, (bytes, bytearray, memoryview)):
        return bytes(value)
    if isinstance(value, tuple) and hasattr(t, "_fields"):
        return {name: to_wire(getattr(value, name)) for name in t._fields}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [to_wire(item) for item in value]
    raise WireError(f"a value of type {t.__module__}.{t.__qualname__} cannot be sent to a page")


def _array_to_wire(array: np.ndarray[Any, Any]) -> Any:
    if array.ndim == 0:
        return to_wire(array.item())
    dtype: np.dtype[Any] = _WIDENED.get(array.dtype, array.dtype.newbyteorder("<"))
    tag = _TAG_OF_DTYPE.get(dtype)
    if tag is None:
        raise WireError(f"an array of dtype {array.dtype} cannot be sent to a page")
    raw = np.ascontiguousarray(array, dtype=dtype).tobytes()
    data = raw if tag == 64 else CBORTag(tag, raw)
    return data if array.ndim == 1 else {"shape": list(array.shape), "data": data}


def _lcm_to_wire(msg: Any) -> dict[str, Any]:
    """The fields of a generated LCM object, without its array length fields."""
    cls = type(msg)
    counts = {dims[0] for dims in cls.__dimensions__ if dims and isinstance(dims[0], str)}
    out: dict[str, Any] = {}
    for slot, type_name, dims in zip(
        cls.__slots__, cls.__typenames__, cls.__dimensions__, strict=True
    ):
        if slot in counts:
            continue
        value = getattr(msg, slot)
        if type_name in LCM_PRIMITIVES:
            out[slot] = value if dims is None or type_name == "byte" else list(value)
        elif dims is None:
            out[slot] = _lcm_to_wire(value)
        else:
            out[slot] = [_lcm_to_wire(item) for item in value]
    return out


def _plain(value: Any, _path: str) -> Any:
    return value


def _none(value: Any, path: str) -> None:
    if value is not None:
        _fail(path, "null", value)


def _scalar(expected: str, cast: Callable[[Any], Any], *accepted: type) -> Converter:
    """A converter that takes exactly the `accepted` types: a bool is no integer."""

    def convert(value: Any, path: str) -> Any:
        if type(value) not in accepted:
            _fail(path, expected, value)
        return cast(value)

    return convert


_SCALARS: dict[Any, Converter] = {
    bool: _scalar("a boolean", bool, bool),
    int: _scalar("an integer", int, int),
    float: _scalar("a number", float, int, float),
    str: _scalar("a string", str, str),
    bytes: _scalar("bytes", bytes, bytes),
    type(None): _none,
    None: _none,
    Any: _plain,
    object: _plain,
    inspect.Parameter.empty: _plain,
}
_LCM_SCALARS = {
    "string": _SCALARS[str],
    "boolean": _SCALARS[bool],
    "float": _SCALARS[float],
    "double": _SCALARS[float],
    **dict.fromkeys(("byte", "int8_t", "int16_t", "int32_t", "int64_t"), _SCALARS[int]),
}


def _lcm_from_wire(cls: Any, value: Any, path: str) -> Any:
    """A generated LCM object from its fields. A missing field keeps its zero value."""
    if type(value) is not dict:
        _fail(path, "an object", value)
    unknown = value.keys() - set(cls.__slots__)
    if unknown:
        raise WireError(f"{path}: unknown field {sorted(unknown)[0]!r}")
    counts = {dims[0] for dims in cls.__dimensions__ if dims and isinstance(dims[0], str)}
    msg = cls()
    for slot, type_name, dims in zip(
        cls.__slots__, cls.__typenames__, cls.__dimensions__, strict=True
    ):
        # A length field is set from its array, whatever the page sent for it.
        if slot in counts or slot not in value:
            continue
        item, field_path = value[slot], f"{path}.{slot}"
        if type_name in LCM_PRIMITIVES:
            convert = _LCM_SCALARS[type_name]
        else:
            convert = functools.partial(_lcm_from_wire, cls._get_field_type(slot))
        if dims is None:
            setattr(msg, slot, convert(item, field_path))
            continue
        if len(dims) != 1:
            raise WireError(f"{field_path}: an array of arrays cannot be sent from a page")
        if isinstance(item, np.ndarray):
            item = item.tobytes() if type_name == "byte" else item.tolist()
        if type_name == "byte":
            _SCALARS[bytes](item, field_path)
        elif type(item) is not list:
            _fail(field_path, "a list", item)
        else:
            item = _each(item, convert, field_path)
        if isinstance(dims[0], str):
            setattr(msg, dims[0], len(item))
        elif len(item) != dims[0]:
            raise WireError(f"{field_path}: expected {dims[0]} items, got {len(item)}")
        setattr(msg, slot, item)
    return msg


_SEQUENCES: dict[Any, Callable[[Iterable[Any]], Any]] = {
    list: list,
    set: set,
    frozenset: frozenset,
    Sequence: list,
    MutableSequence: list,
    Iterable: list,
    Collection: list,
    AbstractSet: set,
}
_MAPPINGS = (dict, Mapping, MutableMapping)

_CONVERTERS: dict[Any, Converter] = {}


def converter(tp: Any) -> Converter:
    """The function that builds a value of type `tp` from plain data.

    Compiled once per type. A type no page value can become gets a converter
    that refuses, so a parameter of that type only fails a call that passes it.
    """
    try:
        return _CONVERTERS[tp]
    except KeyError:
        pass
    except TypeError:  # an unhashable annotation
        return _compile(tp)
    _CONVERTERS[tp] = compiled = _compile(tp)
    return compiled


def _compile(tp: Any) -> Converter:
    if tp in _SCALARS:
        return _SCALARS[tp]
    origin, args = typing.get_origin(tp), typing.get_args(tp)
    if origin is typing.Annotated:
        return converter(args[0])
    if isinstance(tp, typing.NewType):
        return converter(tp.__supertype__)
    if isinstance(tp, typing.TypeVar):
        # A generic method: its bound or its constraints, or anything.
        return converter(tp.__bound__ or typing.Union[tp.__constraints__ or (Any,)])
    if origin is typing.Union or origin is types.UnionType:
        return _union(args)
    if origin is typing.Literal:
        return _literal(args)
    if tp is np.ndarray or origin is np.ndarray or tp is ArrayLike:
        return _ndarray(tp)
    if tp in _SEQUENCES or origin in _SEQUENCES:
        return _sequence(_SEQUENCES[origin or tp], converter(args[0] if args else Any))
    if tp is tuple or origin is tuple:
        if not args or (len(args) == 2 and args[1] is Ellipsis):
            return _sequence(tuple, converter(args[0] if args else Any))
        return _fixed_tuple([converter(arg) for arg in args])
    if tp in _MAPPINGS or origin in _MAPPINGS:
        key, item = args or (Any, Any)
        return _mapping(converter(key), converter(item))
    if isinstance(tp, type) and origin is None:
        if issubclass(tp, enum.Enum):
            return _enum(tp)
        generated = _generated_class(tp)
        if generated is not None:
            return _message(tp, generated)
        if typing.is_typeddict(tp):
            return _typed_dict(tp)
        if issubclass(tp, tuple) and hasattr(tp, "_fields"):
            return lambda value, path: _construct(tp, _fields(value, tp, tp._fields, path), path)
        if dataclasses.is_dataclass(tp):
            return _dataclass(tp)
        if issubclass(tp, BaseModel):
            return _model(tp)
        if _is_plain_message(tp):
            return _plain_message(tp)
        if issubclass(tp, pathlib.PurePath):
            return _path(tp)
    return _unsupported(tp)


def _unsupported(tp: Any) -> Converter:
    name = getattr(tp, "__qualname__", None) or str(tp)

    def convert(_value: Any, path: str) -> NoReturn:
        raise WireError(f"{path}: a page cannot send a value of type {name}")

    return convert


def _union(members: tuple[Any, ...]) -> Converter:
    optional = type(None) in members
    converters = [converter(member) for member in members if member is not type(None)]

    def convert(value: Any, path: str) -> Any:
        if value is None and optional:
            return None
        errors = []
        for member in converters:
            try:
                return member(value, path)
            except WireError as e:
                errors.append(str(e))
        raise WireError(errors[0] if len(errors) == 1 else f"{path}: fits no type of the union")

    return convert


def _literal(choices: tuple[Any, ...]) -> Converter:
    def convert(value: Any, path: str) -> Any:
        for choice in choices:
            if type(choice) is type(value) and choice == value:
                return choice
        raise WireError(f"{path}: expected one of {list(choices)}, got {value!r}")

    return convert


def _enum(tp: type[enum.Enum]) -> Converter:
    def convert(value: Any, path: str) -> Any:
        for member in tp:
            if type(member.value) is type(value) and member.value == value:
                return member
        raise WireError(f"{path}: expected one of {[m.value for m in tp]}, got {value!r}")

    return convert


def _ndarray(tp: Any) -> Converter:
    # NDArray[np.float64] is np.ndarray[Any, np.dtype[np.float64]].
    args = typing.get_args(tp) if typing.get_origin(tp) is np.ndarray else ()
    scalar = typing.get_args(args[1])[0] if len(args) == 2 and typing.get_args(args[1]) else None
    dtype = np.dtype(scalar) if isinstance(scalar, type) else None

    def flat(value: Any, path: str) -> np.ndarray[Any, Any]:
        if isinstance(value, np.ndarray):
            return value
        if type(value) is bytes:
            return np.frombuffer(value, dtype=np.uint8)
        _fail(path, "an array", value)

    def convert(value: Any, path: str) -> np.ndarray[Any, Any]:
        try:
            if type(value) is dict and value.keys() == {"shape", "data"}:
                array = flat(value["data"], path).reshape(value["shape"])
            elif type(value) is list:
                array = np.array(value)
                if array.dtype.kind not in "biuf":
                    _fail(path, "a list of numbers", value)
            else:
                array = flat(value, path)
            return array if dtype is None else array.astype(dtype, copy=False)
        except (ValueError, TypeError) as e:
            if isinstance(e, WireError):
                raise
            raise WireError(f"{path}: {e}") from e

    return convert


def _each(items: Iterable[Any], item: Converter, path: str) -> list[Any]:
    """Convert every element. The index is worked out only for a failure."""
    try:
        return [item(element, path) for element in items]
    except WireError:
        for i, element in enumerate(items):
            item(element, f"{path}[{i}]")
        raise


def _sequence(build: Callable[[Iterable[Any]], Any], item: Converter) -> Converter:
    def convert(value: Any, path: str) -> Any:
        if isinstance(value, np.ndarray):
            value = value.tolist()
        if type(value) is not list:
            _fail(path, "a list", value)
        return build(_each(value, item, path))

    return convert


def _fixed_tuple(items: list[Converter]) -> Converter:
    def convert(value: Any, path: str) -> Any:
        if type(value) is not list or len(value) != len(items):
            _fail(path, f"a list of {len(items)} items", value)
        return tuple(
            item(element, f"{path}[{i}]")
            for i, (item, element) in enumerate(zip(items, value, strict=True))
        )

    return convert


def _mapping(key: Converter, item: Converter) -> Converter:
    def convert_key(name: Any, path: str) -> Any:
        try:
            return key(name, path)
        except WireError:
            # A page's map keys are strings, so a result's integer keys return as text.
            if type(name) is str and name.lstrip("-").isdigit():
                return key(int(name), path)
            raise

    def convert(value: Any, path: str) -> Any:
        if type(value) is not dict:
            _fail(path, "an object", value)
        return {
            convert_key(name, f"{path} key {name!r}"): item(element, f"{path}[{name!r}]")
            for name, element in value.items()
        }

    return convert


def _fields(value: Any, tp: Any, declared: Iterable[str], path: str) -> dict[str, Any]:
    """The `declared` fields of class `tp` in `value`, each built by its annotation."""
    if type(value) is not dict:
        _fail(path, "an object", value)
    hints = _class_annotations(tp)
    unknown = value.keys() - set(declared)
    if unknown:
        raise WireError(f"{path}: unknown field {sorted(unknown, key=str)[0]!r}")
    out = {}
    for name, element in value.items():
        if name not in hints and any(
            name in vars(base).get("__annotations__", {}) for base in tp.__mro__
        ):
            raise WireError(f"{path}.{name}: its type annotation cannot be resolved")
        out[name] = converter(hints.get(name, Any))(element, f"{path}.{name}")
    return out


def _construct(tp: type, fields: dict[str, Any], path: str) -> Any:
    try:
        return tp(**fields)
    except Exception as e:  # whatever the class's own constructor refuses
        raise WireError(f"{path}: {e}") from e


def _message(tp: Any, generated: type) -> Converter:
    def convert(value: Any, path: str) -> Any:
        msg = _lcm_from_wire(generated, value, path)
        try:
            return tp.lcm_decode(msg.lcm_encode())
        except Exception as e:  # the message's own encode and decode checks
            raise WireError(f"{path}: {e}") from e

    return convert


def _typed_dict(tp: Any) -> Converter:
    def convert(value: Any, path: str) -> Any:
        out = _fields(value, tp, tp.__annotations__, path)
        missing = tp.__required_keys__ - out.keys()
        if missing:
            raise WireError(f"{path}: missing field {sorted(missing)[0]!r}")
        return out

    return convert


def _dataclass(tp: Any) -> Converter:
    names = [f.name for f in dataclasses.fields(tp)]
    # A result holds every field, so the ones __init__ does not take are dropped.
    init = {f.name for f in dataclasses.fields(tp) if f.init}

    def convert(value: Any, path: str) -> Any:
        fields = _fields(value, tp, names, path)
        return _construct(tp, {k: v for k, v in fields.items() if k in init}, path)

    return convert


def _plain_message(tp: Any) -> Converter:
    bind = binder(tp.__init__)

    def convert(value: Any, path: str) -> Any:
        args, kwargs = bind(value, f"{path}.")
        try:
            return tp(*args, **kwargs)
        except Exception as e:  # whatever the message's own constructor refuses
            raise WireError(f"{path}: {e}") from e

    return convert


def _path(tp: Any) -> Converter:
    def convert(value: Any, path: str) -> Any:
        return tp(_SCALARS[str](value, path))

    return convert


def _model(tp: type[BaseModel]) -> Converter:
    def convert(value: Any, path: str) -> Any:
        if type(value) is not dict:
            _fail(path, "an object", value)
        fields = dict(value)
        for name, field in tp.model_fields.items():
            if name in fields:
                try:
                    fields[name] = converter(field.annotation)(fields[name], f"{path}.{name}")
                except WireError:
                    pass  # left as plain data: the model's own validators decide
        try:
            return tp.model_validate(fields)
        except ValidationError as e:
            error = e.errors()[0]
            where = ".".join(str(part) for part in (path, *error["loc"]))
            raise WireError(f"{where}: {error['msg']}") from e

    return convert


@functools.lru_cache(maxsize=256)
def binder(
    fn: Callable[..., Any], *, skip_self: bool = True
) -> Callable[..., tuple[list[Any], dict[str, Any]]]:
    """Compile the signature of `fn` into a function that builds its arguments.

    Args:
        fn: A method as defined on its class, with `self` first.
        skip_self: Drop the receiver of an instance or class method.

    Returns:
        A function from a page's plain data (a map of parameter names, a list
        of positional values, or None) to the positional and keyword arguments
        to call the method with. It raises `WireError`, naming the argument,
        when one is missing, unknown or does not fit its parameter's type.
    """
    parameters = list(inspect.signature(fn).parameters.values())
    if skip_self:
        parameters = parameters[1:]
    variadic = any(
        p.kind in (inspect.Parameter.VAR_POSITIONAL, inspect.Parameter.VAR_KEYWORD)
        for p in parameters
    )
    positional = [p for p in parameters if p.kind is not inspect.Parameter.KEYWORD_ONLY]
    names = {p.name for p in parameters}
    hints = resolved_annotations(fn)

    def bind(arguments: Any, prefix: str = "") -> tuple[list[Any], dict[str, Any]]:
        if variadic:
            raise WireError(f"{prefix}*args and **kwargs cannot be passed from a page")
        if arguments is None:
            arguments = {}
        if type(arguments) is list:
            if len(arguments) > len(positional):
                raise WireError(
                    f"{prefix}expected at most {len(positional)} values, got {len(arguments)}"
                )
            arguments = {p.name: value for p, value in zip(positional, arguments, strict=False)}
        elif type(arguments) is not dict:
            raise WireError(f"{prefix}expected an object or a list, got {_kind(arguments)}")
        unknown = arguments.keys() - names
        if unknown:
            raise WireError(f"{prefix}{sorted(unknown, key=str)[0]}: not a parameter")
        args: list[Any] = []
        kwargs: dict[str, Any] = {}
        for p in parameters:
            path = f"{prefix}{p.name}"
            if p.name not in arguments:
                if p.default is inspect.Parameter.empty:
                    raise WireError(f"{path}: missing")
                if p.kind is inspect.Parameter.POSITIONAL_ONLY:
                    args.append(p.default)  # holds the place of the values after it
                continue
            if p.annotation is not inspect.Parameter.empty and p.name not in hints:
                raise WireError(f"{path}: its type annotation cannot be resolved")
            value = converter(hints.get(p.name, Any))(arguments[p.name], path)
            if p.kind is inspect.Parameter.POSITIONAL_ONLY:
                args.append(value)
            else:
                kwargs[p.name] = value
        return args, kwargs

    return bind


@dataclasses.dataclass(frozen=True)
class RefusedCall:
    code: str
    message: str


@dataclasses.dataclass(frozen=True)
class UnansweredCall:
    """The native process that serves the method went away before it answered."""


def invoke_web_rpc(method: Callable[..., Any], call: WebRpcCall) -> Any:
    """Use the implementation and annotations of this deployed module."""
    try:
        bind = (
            binder(method.__func__) if inspect.ismethod(method) else binder(method, skip_self=False)
        )
        args, kwargs = bind(loads(call.payload))
    except WireError as e:
        return RefusedCall("bad_argument", str(e))
    if time.monotonic() >= call.deadline:
        return RefusedCall("timeout", "the call expired before the method could start")
    try:
        return method(*args, **kwargs)
    except NoAnswerError:
        return UnansweredCall()
