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


"""Writes dimos/msgs/raw/<package>/<Type>.py for each dimos/messages/<package>/<Type>.lcm, as the dimensionalOS lcm-gen fork would; setup.py runs it, so it is stdlib only."""

from __future__ import annotations

import ctypes
import os
from pathlib import Path
import re
import sys
from typing import NamedTuple

MESSAGES_DIR = Path(__file__).resolve().parent

PRIMITIVES = {
    "int8_t",
    "int16_t",
    "int32_t",
    "int64_t",
    "byte",
    "float",
    "double",
    "string",
    "boolean",
}
STRUCT_FORMAT = {"byte": "B", "boolean": "b", "int8_t": "b", "int16_t": "h", "int32_t": "i", "int64_t": "q", "float": "f", "double": "d"}  # fmt: skip
PRIMITIVE_SIZE = {"byte": 1, "boolean": 1, "int8_t": 1, "int16_t": 2, "int32_t": 4, "int64_t": 8, "float": 4, "double": 8}  # fmt: skip
INITIALIZER = {"byte": "0", "boolean": "False", "int8_t": "0", "int16_t": "0", "int32_t": "0", "int64_t": "0", "float": "0.0", "double": "0.0", "string": '""'}  # fmt: skip
CONST, VAR = 0, 1


class Dimension(NamedTuple):
    mode: int
    size: str


class Member(NamedTuple):
    name: str
    type: str  # full name: "int32_t", or "package.Type"
    dimensions: list[Dimension]


class Struct(NamedTuple):
    package: str
    name: str
    members: list[Member]
    constants: list[tuple[str, str]]


def parse(text: str) -> Struct:
    """Parse a .lcm file holding one struct, the subset of lcm-gen's grammar dimos/messages uses."""
    text = re.sub(r"//[^\n]*|/\*.*?\*/", " ", text, flags=re.DOTALL)
    tokens: list[str] = re.findall(r"[A-Za-z_][\w.]*|[-+]?[0-9][\w.+-]*|[{}\[\];,=]", text)
    position = 0

    def take(expected: str | None = None) -> str:
        nonlocal position
        token = tokens[position]
        if expected is not None and token != expected:
            raise SyntaxError(f"expected {expected!r}, got {token!r}")
        position += 1
        return token

    package = ""
    if tokens[0] == "package":
        take()
        package = take()
        take(";")
    take("struct")
    name = take()
    take("{")
    members: list[Member] = []
    constants: dict[str, tuple[str, str]] = {}

    def full_name(type_name: str) -> str:
        if "." in type_name or type_name in PRIMITIVES or not package:
            return type_name
        return f"{package}.{type_name}"

    while tokens[position] != "}":
        if tokens[position] == "const":
            take()
            const_type = take()
            while True:
                const_name = take()
                take("=")
                constants[const_name] = (const_type, take())
                if take() == ";":
                    break
            continue
        member_type = full_name(take())
        while True:
            member_name = take()
            dimensions = []
            while tokens[position] == "[":
                take()
                size = take()
                if size[0].isdigit():
                    dimensions.append(Dimension(CONST, size))
                elif size in constants:
                    dimensions.append(Dimension(CONST, constants[size][1]))
                else:
                    dimensions.append(Dimension(VAR, size))
                take("]")
            if len(dimensions) > 1:
                raise SyntaxError(f"{name}.{member_name}: arrays of arrays aren't supported")
            members.append(Member(member_name, member_type, dimensions))
            if take() == ";":
                break
    return Struct(package, name, members, [(k, v) for k, (_, v) in constants.items()])


def struct_hash(struct: Struct) -> int:
    """lcm-gen's base hash: member names, primitive types and dimensions, not the struct's name."""

    def update(value: int, char: int) -> int:
        # lcm-gen adds a C char and keeps an int64_t, so both wrap the way C's do.
        return ctypes.c_int64(((value << 8) ^ (value >> 55)) + ctypes.c_int8(char).value).value

    def update_string(value: int, string: str) -> int:
        value = update(value, len(string))
        for char in string.encode():
            value = update(value, char)
        return value

    value = 0x12345678
    for member in struct.members:
        value = update_string(value, member.name)
        if member.type in PRIMITIVES:
            value = update_string(value, member.type)
        value = update(value, len(member.dimensions))
        for dimension in member.dimensions:
            value = update(value, dimension.mode)
            value = update_string(value, dimension.size)
    return value & 0xFFFFFFFFFFFFFFFF


# The methods lcm-gen writes the same way into every class.
LCM_DECODE = """\
    @classmethod
    def lcm_decode(cls, data: bytes):
        if hasattr(data, 'read'):
            buf = data
        else:
            buf = BytesIO(data)
        if buf.read(8) != cls._get_packed_fingerprint():
            raise ValueError("Decode error")
        return cls._decode_one(buf)
"""
GET_FIELD_TYPE = """\
    @classmethod
    def _get_field_type(cls, field_name):
        \"\"\"Get the type for a field from annotations.\"\"\"
        annotation = cls.__annotations__.get(field_name)
        if annotation is None:
            return None
        if isinstance(annotation, str):
            module = sys.modules[cls.__module__]
            if hasattr(module, annotation):
                return getattr(module, annotation)
            return None
        return annotation
"""
PACKED_FINGERPRINT = """\
    _packed_fingerprint = None

    @classmethod
    def _get_packed_fingerprint(cls):
        if cls._packed_fingerprint is None:
            cls._packed_fingerprint = struct.pack(">Q", cls._get_hash_recursive([]))
        return cls._packed_fingerprint

    def get_hash(self):
        \"\"\"Get the LCM hash of the struct\"\"\"
        return struct.unpack(">Q", cls._get_packed_fingerprint())[0]
"""


def emit(struct: Struct) -> str:
    """Python source for struct, matching lcm-gen --python (dimensionalOS fork) but for docstrings."""
    own = f"{struct.package}.{struct.name}" if struct.package else struct.name
    referenced = sorted(
        {m.type for m in struct.members if m.type not in PRIMITIVES and m.type != own}
    )
    short_names = [t.rsplit(".", 1)[-1] for t in referenced]
    local = {own: struct.name}
    imports = []
    for type_name in referenced:
        package, _, short = type_name.rpartition(".")
        clash = short_names.count(short) > 1 or short == struct.name
        local[type_name] = f"{package}_{short}" if clash else short
        module = f".{short}" if package == struct.package else f"..{package}.{short}"
        alias = f" as {local[type_name]}" if clash else ""
        imports.append(f"from {module} import {short}{alias}")

    lines: list[str] = []

    def out(indent: int, line: str = "") -> None:
        lines.append(" " * 4 * indent + line if line else "")

    out(0, '"""LCM type definitions')
    out(0, "This file automatically generated by lcm.")
    out(0, "DO NOT MODIFY BY HAND!!!!")
    out(0, '"""')
    out(0)
    out(0, "from io import BytesIO")
    out(0, "import struct")
    out(0, "import sys")
    out(0)
    for line in imports:
        out(0, line)
    out(0)
    out(0, f"class {struct.name}(object):")
    out(1, f'msg_name = "{own}"')
    out(0)
    out(1, "__slots__ = [" + ", ".join(f'"{m.name}"' for m in struct.members) + "]")
    out(0)
    out(1, "__typenames__ = [" + ", ".join(f'"{m.type}"' for m in struct.members) + "]")
    out(0)

    def dimensions_literal(member: Member) -> str:
        if not member.dimensions:
            return "None"
        sizes = [d.size if d.mode == CONST else f'"{d.size}"' for d in member.dimensions]
        return "[" + ", ".join(sizes) + "]"

    out(1, "__dimensions__ = [" + ", ".join(dimensions_literal(m) for m in struct.members) + "]")
    out(0)
    for member in struct.members:
        if member.type in PRIMITIVES:
            annotation = f"'{member.type}'"
        elif member.type == own:
            annotation = f"'{struct.name}'"
        else:
            annotation = local[member.type]
        out(1, f"{member.name}: {annotation}")
    if struct.members:
        out(0)
    for const_name, value in struct.constants:
        out(1, f"{const_name} = {value}")
    if struct.constants:
        out(0)

    def initializer(member: Member, dim: int) -> str:
        if dim == len(member.dimensions):
            return INITIALIZER.get(member.type) or f"{local[member.type]}()"
        if dim == len(member.dimensions) - 1 and member.type == "byte":
            return 'b""'
        dimension = member.dimensions[dim]
        if dimension.mode == VAR:
            return "[]"
        return f"[ {initializer(member, dim + 1)} for dim{dim} in range({dimension.size}) ]"

    # Nested messages and lists must be constructed per instance, not at import time.
    mutable = {
        m.name
        for m in struct.members
        if m.type not in PRIMITIVES or (m.dimensions and m.type != "byte")
    }
    arguments = "".join(
        f", {m.name}={'None' if m.name in mutable else initializer(m, 0)}" for m in struct.members
    )
    out(1, f"def __init__(self{arguments}):")
    for member in struct.members:
        suffix = "".join(f"[{d.size}]" for d in member.dimensions)
        out(2, f"# LCM Type: {member.type}{suffix}")
        value = member.name
        if value in mutable:
            value = f"{initializer(member, 0)} if {value} is None else {value}"
        out(2, f"self.{member.name} = {value}")
    if not struct.members:
        out(2, "pass")
    out(0)

    out(1, "def lcm_encode(self):")
    out(2, "buf = BytesIO()")
    out(2, f"buf.write({struct.name}._get_packed_fingerprint())")
    out(2, "self._encode_one(buf)")
    out(2, "return buf.getvalue()")
    out(0)

    def size_of(dimension: Dimension) -> str:
        return dimension.size if dimension.mode == CONST else f"self.{dimension.size}"

    pending: list[Member] = []

    def flush_write() -> None:
        if pending:
            formats = "".join(STRUCT_FORMAT[m.type] for m in pending)
            values = ", ".join(f"self.{m.name}" for m in pending)
            out(2, f'buf.write(struct.pack(">{formats}", {values}))')
            pending.clear()

    def encode_one(member: Member, accessor: str, indent: int) -> None:
        kind = member.type
        if kind == "string":
            out(indent, f"__{member.name}_encoded = {accessor}.encode('utf-8')")
            out(indent, f"buf.write(struct.pack('>I', len(__{member.name}_encoded)+1))")
            out(indent, f"buf.write(__{member.name}_encoded)")
            out(indent, 'buf.write(b"\\0")')
        elif kind == "byte":
            out(indent, f"buf.write(struct.pack('B', {accessor}))")
        elif kind in ("int8_t", "boolean"):
            out(indent, f"buf.write(struct.pack('b', {accessor}))")
        elif kind in STRUCT_FORMAT:
            out(indent, f"buf.write(struct.pack('>{STRUCT_FORMAT[kind]}', {accessor}))")
        else:
            gpf = "_get_packed_fingerprint()"
            out(indent, f"assert {accessor}.{gpf} == {local[kind]}.{gpf}")
            out(indent, f"{accessor}._encode_one(buf)")

    out(1, "def _encode_one(self, buf):")
    if not struct.members:
        out(2, "pass")
    for member in struct.members:
        if not member.dimensions:
            if member.type in STRUCT_FORMAT:
                pending.append(member)
            else:
                flush_write()
                encode_one(member, f"self.{member.name}", 2)
            continue
        flush_write()
        accessor = f"self.{member.name}"
        (dimension,) = member.dimensions
        if member.type == "byte":
            out(2, f"buf.write(bytearray({accessor}[:{size_of(dimension)}]))")
        elif member.type in STRUCT_FORMAT:
            fmt = STRUCT_FORMAT[member.type]
            if dimension.mode == CONST:
                out(2, f"buf.write(struct.pack('>{dimension.size}{fmt}', *{accessor}[:{dimension.size}]))")  # fmt: skip
            else:
                out(2, f"buf.write(struct.pack('>%d{fmt}' % self.{dimension.size}, *{accessor}[:self.{dimension.size}]))")  # fmt: skip
        else:
            out(2, f"for i0 in range({size_of(dimension)}):")
            encode_one(member, f"{accessor}[i0]", 3)
    flush_write()
    out(0)

    lines.extend(LCM_DECODE.splitlines())

    def flush_read() -> None:
        if pending:
            names = ", ".join(f"self.{m.name}" for m in pending)
            formats = "".join(STRUCT_FORMAT[m.type] for m in pending)
            size = sum(PRIMITIVE_SIZE[m.type] for m in pending)
            first = "[0]" if len(pending) == 1 else ""
            out(2, f'{names} = struct.unpack(">{formats}", buf.read({size})){first}')
            pending.clear()

    def decode_one(member: Member, accessor: str, indent: int, suffix: str) -> None:
        kind = member.type
        if kind == "string":
            out(indent, f"__{member.name}_len = struct.unpack('>I', buf.read(4))[0]")
            out(indent, f"{accessor}buf.read(__{member.name}_len)[:-1].decode('utf-8', 'replace'){suffix}")  # fmt: skip
        elif kind == "byte":
            out(indent, f"{accessor}struct.unpack('B', buf.read(1))[0]{suffix}")
        elif kind == "boolean":
            out(indent, f"{accessor}bool(struct.unpack('b', buf.read(1))[0]){suffix}")
        elif kind == "int8_t":
            out(indent, f"{accessor}struct.unpack('b', buf.read(1))[0]{suffix}")
        elif kind in STRUCT_FORMAT:
            read = f"buf.read({PRIMITIVE_SIZE[kind]})"
            out(indent, f"{accessor}struct.unpack('>{STRUCT_FORMAT[kind]}', {read})[0]{suffix}")
        else:
            out(indent, f"{accessor}cls._get_field_type('{member.name}')._decode_one(buf){suffix}")

    def decode_list(member: Member, accessor: str, indent: int, last: Dimension) -> None:
        kind, suffix = member.type, ""
        fmt, size = STRUCT_FORMAT[kind], PRIMITIVE_SIZE[kind]
        if kind == "byte":
            out(indent, f"{accessor}buf.read({size_of(last)}){suffix}")
        elif kind == "boolean" and last.mode == CONST:
            read = f"buf.read({int(last.size, 0) * size})"
            out(indent, f"{accessor}[bool(x) for x in struct.unpack('>{last.size}{fmt}', {read})]{suffix}")  # fmt: skip
        elif kind == "boolean":
            read = f"buf.read(self.{last.size})"
            out(indent, f"{accessor}[bool(x) for x in struct.unpack('>%d{fmt}' % self.{last.size}, {read})]{suffix}")  # fmt: skip
        elif last.mode == CONST:
            read = f"buf.read({int(last.size, 0) * size})"
            out(indent, f"{accessor}struct.unpack('>{last.size}{fmt}', {read}){suffix}")
        else:
            read = (
                f"buf.read(self.{last.size} * {size})"
                if size > 1
                else f"buf.read(self.{last.size})"
            )
            out(indent, f"{accessor}struct.unpack('>%d{fmt}' % self.{last.size}, {read}){suffix}")

    out(1, "@classmethod")
    out(1, "def _decode_one(cls, buf):")
    # Decode fills every field. Avoid building throwaway defaults, but keep subclass setup.
    if mutable:
        out(2, f"self = cls.__new__(cls) if cls is {struct.name} else cls()")
    else:
        out(2, "self = cls()")
    for member in struct.members:
        if not member.dimensions:
            if member.type in STRUCT_FORMAT and member.type != "boolean":
                pending.append(member)
            else:
                flush_read()
                decode_one(member, f"self.{member.name} = ", 2, "")
            continue
        flush_read()
        accessor = f"self.{member.name}"
        (dimension,) = member.dimensions
        if member.type in STRUCT_FORMAT:
            decode_list(member, f"{accessor} = ", 2, dimension)
        else:
            out(2, f"{accessor} = []")
            out(2, f"for i0 in range({size_of(dimension)}):")
            decode_one(member, f"{accessor}.append(", 3, ")")
    flush_read()
    out(2, "return self")
    out(0)

    lines.extend(GET_FIELD_TYPE.splitlines())

    out(1, "@classmethod")
    out(1, "def _get_hash_recursive(cls, parents):")
    out(2, "if cls in parents: return 0")
    compound = [m for m in struct.members if m.type not in PRIMITIVES]
    if compound:
        out(2, "newparents = parents + [cls]")
    children = "".join(f"+ {local[m.type]}._get_hash_recursive(newparents)" for m in compound)
    out(2, f"tmphash = (0x{struct_hash(struct):x}{children}) & 0xffffffffffffffff")
    out(2, "tmphash  = (((tmphash<<1)&0xffffffffffffffff) + (tmphash>>63)) & 0xffffffffffffffff")
    out(2, "return tmphash")
    lines.extend(PACKED_FINGERPRINT.splitlines())
    return "\n".join(lines)


def generate(out_dir: Path, messages_dir: Path = MESSAGES_DIR) -> None:
    """Write one module per .lcm and delete modules whose .lcm is gone; a reinstall while dimos runs never leaves a module missing."""
    written = set()
    for lcm_file in sorted(messages_dir.glob("*/*.lcm")):
        struct = parse(lcm_file.read_text())
        if struct.name != lcm_file.stem or struct.package != lcm_file.parent.name:
            raise ValueError(f"{lcm_file} defines {struct.package}.{struct.name}")
        target = out_dir / struct.package / f"{struct.name}.py"
        written.add(target)
        source = emit(struct) + "\n"
        if target.is_file() and target.read_text() == source:
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        staged = target.with_name(f".{target.name}.{os.getpid()}.tmp")
        staged.write_text(source)
        os.replace(staged, target)
    for stale in out_dir.glob("*/*.py"):
        if stale not in written:
            stale.unlink()


if __name__ == "__main__":
    generate(Path(sys.argv[1]))
