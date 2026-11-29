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

"""Generic `<msg_name>.lcm.v1` web codec: a DimOS message as its LCM bytes.

The frame is `msg.lcm_encode()` verbatim (8-byte packed fingerprint, then the
big-endian LCM fields) and the channel's params["lcm"] carries the message's
schema, exported from the generated dimos_lcm class, so the browser SDK
decodes any DimOS message from the manifest alone (web/sdk/src/decoders/lcm.ts).

Import-light: codecs.py and cockpit.py import this module at module scope and
their import-lightness tests keep them free of numpy and the bridge runtime,
so the generated class a schema comes from is resolved by name
(dimos.msgs.helpers.lcm_msg_type) when a schema is needed (authoring time),
never at import time.
"""

from __future__ import annotations

from collections.abc import Mapping
import re
from typing import Any

from dimos.msgs.helpers import lcm_msg_type

LCM_V1_SUFFIX = ".lcm.v1"
LCM_PRIMITIVES = frozenset(
    {"int8_t", "int16_t", "int32_t", "int64_t", "float", "double", "string", "boolean", "byte"}
)

# DimOS messages whose lcm_encode() bytes are the wrong thing to stream by
# default; an explicit encoding="<msg_name>.lcm.v1" still opts in.
NO_DEFAULT: dict[str, str] = {
    "sensor_msgs.Image": "raw pixel buffers; use encoding='jpeg.v1' or a custom @web_encoder",
}

_FINGERPRINT_RE = re.compile(r"^[0-9a-f]{16}$")


def _is_generated(message_type: type[Any]) -> bool:
    """A generated class from the dimos_lcm wheel (or its vendored lcm_msgs copy)."""
    return message_type.__module__.partition(".")[0] in ("dimos_lcm", "lcm_msgs")


def lcm_type_name(message_type: type[Any]) -> str | None:
    """The '<package>.<Type>' whose wire format `message_type.lcm_encode()`
    writes, None for a type that is not a DimOS message. A generated class is
    named by its module path (its own msg_name is unqualified for some types),
    an overlay by its msg_name."""
    if not callable(getattr(message_type, "lcm_encode", None)):
        return None
    if _is_generated(message_type):
        return canonical_name(message_type)
    msg_name = getattr(message_type, "msg_name", None)
    return msg_name if isinstance(msg_name, str) and msg_name.count(".") == 1 else None


# These wrappers have dedicated data-only decoders. Some reuse a generated
# message as the binary carrier while exposing different fields in Python.
_RPC_CARRIERS = {
    "agent_msgs.AgentNotice": "std_msgs.String",
    "agent_msgs.AgentStep": "std_msgs.String",
    "sim_msgs.Contacts": "std_msgs.String",
    "nav_msgs.LineSegments3D": "nav_msgs.Path",
}


def rpc_binary_schema(wire_type: str) -> type[Any] | None:
    carrier = _RPC_CARRIERS.get(wire_type)
    return lcm_msg_type(carrier) if carrier else None


def rpc_message_input(annotation: type[Any] | None) -> dict[str, Any] | None:
    """Only data-only LCM codecs may receive bytes from a viewer."""
    if annotation is None or not callable(getattr(annotation, "lcm_decode", None)):
        return None
    wire_type = lcm_type_name(annotation)
    if wire_type is None:
        return None
    # A generated codec, or the in-tree wrapper for that exact wire type.
    # A msg_name on an arbitrary Python serializer is not a wire contract.
    if not _is_generated(annotation) and annotation.__module__ != f"dimos.msgs.{wire_type}":
        return None
    try:
        schema_class_for(annotation)
    except ValueError:
        if wire_type not in _RPC_CARRIERS and wire_type not in {
            "files.File",
            "shape_msgs.TriangleMesh",
            "sensor_msgs.ImuInfo",
            "visualization_msgs.EntityMarkers",
            "trajectory_msgs.JointTrajectory",
            "trajectory_msgs.TrajectoryPoint",
            "trajectory_msgs.TrajectoryStatus",
            "sensor_msgs.JointCommand",
            "sensor_msgs.MotorCommandArray",
            "sensor_msgs.RobotState",
        }:
            return None
        return {"wireType": wire_type, "inputs": ["lcm"]}
    return {"wireType": wire_type, "inputs": ["lcm", "fields"]}


def default_encoding(message_type: type[Any], dir: str) -> str:
    """The encoding a Channel declared without one compiles to: <type>.lcm.v1
    for rx DimOS messages, json.v1 otherwise."""
    type_name = lcm_type_name(message_type) if dir == "rx" else None
    if type_name is None:
        return "json.v1"
    reason = NO_DEFAULT.get(type_name)
    if reason is not None:
        raise ValueError(f"{type_name} has no default web encoding ({reason})")
    return f"{type_name}{LCM_V1_SUFFIX}"


def schema_class_for(message_type: type[Any]) -> type[Any]:
    """The generated dimos_lcm class carrying the schema `message_type.lcm_encode()`
    writes: the class itself when it is generated, else the class its msg_name
    names (an overlay's own fingerprint method can be inherited from another
    message: PoseStamped carries Pose's). ValueError, with the reason, when the
    type has no LCM schema."""
    name = f"{message_type.__module__}.{message_type.__qualname__}"
    if not callable(getattr(message_type, "lcm_encode", None)):
        raise ValueError(f"{name} is not a DimOS message (no lcm_encode)")
    if _is_generated(message_type):
        generated: Any = message_type
        type_name = canonical_name(message_type)
    else:
        msg_name = getattr(message_type, "msg_name", None)
        if not isinstance(msg_name, str) or msg_name.count(".") != 1:
            raise ValueError(f"{name}.msg_name must be '<package>.<Type>', got {msg_name!r}")
        type_name = msg_name
        try:
            generated = lcm_msg_type(msg_name)
        except (ImportError, AttributeError) as e:
            raise ValueError(
                f"{name} ({msg_name}) has no generated dimos_lcm.{msg_name} class: hand-written "
                "message types have no LCM schema; register an explicit @web_encoder"
            ) from e
    if not isinstance(generated, type) or not all(
        hasattr(generated, attr)
        for attr in ("__slots__", "__typenames__", "__dimensions__", "_get_packed_fingerprint")
    ):
        raise ValueError(
            f"{name} ({type_name}) has no generated dimos_lcm.{type_name} class; "
            "register an explicit @web_encoder"
        )
    if generated is not message_type and "_get_packed_fingerprint" in vars(message_type):
        own = _fingerprint(message_type)
        expected = _fingerprint(generated)
        if own != expected:
            raise ValueError(
                f"{name} declares its own LCM fingerprint {own} but the {type_name} schema "
                f"has {expected}: its lcm_encode() does not write the schema's wire format"
            )
    return generated


def _fingerprint(cls: Any) -> str:
    """A generated class's packed fingerprint as the 16 hex chars of params["lcm"]["fp"]."""
    return str(cls._get_packed_fingerprint().hex())


def canonical_name(generated: type[Any]) -> str:
    """'<package>.<Type>' of a generated class, from its module path: the
    generated msg_name is unqualified for some types, and nested field types
    resolve into the wheel's vendored lcm_msgs copy of the same classes."""
    package = generated.__module__.split(".")[1]
    return f"{package}.{generated.__name__}"


def export_schema(generated: type[Any]) -> dict[str, Any]:
    """The compact wire schema {type, fp, structs} the browser decoder compiles:
    structs map canonical names to [field, type, dims] rows in wire order, dims
    None (scalar), [n] (fixed length) or ["<count field>"] (variable length)."""
    structs: dict[str, list[list[Any]]] = {}

    def walk(cls: type[Any]) -> str:
        name = canonical_name(cls)
        if name not in structs:
            rows: list[list[Any]] = []
            structs[name] = rows
            for slot, type_name, dims in zip(
                cls.__slots__, cls.__typenames__, cls.__dimensions__, strict=True
            ):
                field_type = (
                    type_name if type_name in LCM_PRIMITIVES else walk(cls._get_field_type(slot))
                )
                rows.append([slot, field_type, None if dims is None else list(dims)])
        return name

    root = walk(generated)
    return {"type": root, "fp": _fingerprint(generated), "structs": structs}


def check_lcm_params(params: Mapping[str, Any]) -> None:
    """The channel's params must carry the schema cockpit() exported."""
    schema = params.get("lcm")
    if not (
        isinstance(schema, Mapping)
        and isinstance(schema.get("type"), str)
        and isinstance(schema.get("fp"), str)
        and _FINGERPRINT_RE.match(schema["fp"])
        and isinstance(schema.get("structs"), Mapping)
    ):
        raise ValueError(
            "*.lcm.v1 channels need params['lcm'] = {type, fp, structs}; cockpit() fills it in"
        )


def encode_lcm_v1(msg: Any, params: Mapping[str, Any]) -> bytes:
    """The generic *.lcm.v1 encoder: the message's own LCM bytes, refused (the
    bridge drops the sample and logs) when their fingerprint is not the one the
    channel's schema promised the browser."""
    data: bytes = msg.lcm_encode()
    schema = params["lcm"]
    fingerprint = data[:8].hex()
    if fingerprint != schema["fp"]:
        raise ValueError(
            f"{type(msg).__qualname__}.lcm_encode() wrote fingerprint {fingerprint}, "
            f"the channel schema {schema['type']} expects {schema['fp']}"
        )
    return data
