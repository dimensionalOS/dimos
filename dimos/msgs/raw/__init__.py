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

"""Generates each dimos.msgs.raw.<package>.<Type> on import from dimos/messages; stdlib only and py3.9, since habitat loads it without dimos."""

from __future__ import annotations

import hashlib
import importlib.abc
import importlib.machinery
import importlib.util
import os
from pathlib import Path
import re
import sys
import tempfile
import types
from typing import NamedTuple

MESSAGES_DIR = Path(__file__).resolve().parents[2] / "messages"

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
            members.append(Member(member_name, member_type, dimensions))
            if take() == ";":
                break
    return Struct(package, name, members, [(k, v) for k, (_, v) in constants.items()])


def struct_hash(struct: Struct) -> int:
    """lcm-gen's base hash: member names, primitive types and dimensions, not the struct's name."""

    def update(value: int, char: int) -> int:
        signed_char = char - 256 if char > 127 else char
        value = ((value << 8) ^ (value >> 55)) + signed_char
        return (value + 2**63) % 2**64 - 2**63  # wrap like C's int64_t

    def update_string(value: int, string: str) -> int:
        value = update(value, len(string) % 256)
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

    arguments = "".join(f", {m.name}={initializer(m, 0)}" for m in struct.members)
    out(1, f"def __init__(self{arguments}):")
    for member in struct.members:
        suffix = "".join(f"[{d.size}]" for d in member.dimensions)
        out(2, f"# LCM Type: {member.type}{suffix}")
        out(2, f"self.{member.name} = {member.name}")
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
        n = 0
        for n, dimension in enumerate(member.dimensions[:-1]):
            accessor += f"[i{n}]"
            out(2 + n, f"for i{n} in range({size_of(dimension)}):")
        n = len(member.dimensions) - 1
        last = member.dimensions[-1]
        if member.type in STRUCT_FORMAT:
            if member.type == "byte":
                out(2 + n, f"buf.write(bytearray({accessor}[:{size_of(last)}]))")
            elif last.mode == CONST:
                fmt = STRUCT_FORMAT[member.type]
                out(
                    2 + n, f"buf.write(struct.pack('>{last.size}{fmt}', *{accessor}[:{last.size}]))"
                )
            else:
                fmt = STRUCT_FORMAT[member.type]
                out(2 + n, f"buf.write(struct.pack('>%d{fmt}' % self.{last.size}, *{accessor}[:self.{last.size}]))")  # fmt: skip
        else:
            out(2 + n, f"for i{n} in range({size_of(last)}):")
            encode_one(member, f"{accessor}[i{n}]", n + 3)
    flush_write()
    out(0)

    out(1, "@classmethod")
    out(1, "def lcm_decode(cls, data: bytes):")
    out(2, "if hasattr(data, 'read'):")
    out(3, "buf = data")
    out(2, "else:")
    out(3, "buf = BytesIO(data)")
    out(2, "if buf.read(8) != cls._get_packed_fingerprint():")
    out(3, 'raise ValueError("Decode error")')
    out(2, "return cls._decode_one(buf)")
    out(0)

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

    def decode_list(
        member: Member, accessor: str, indent: int, first: bool, last: Dimension
    ) -> None:
        kind, suffix = member.type, ("" if first else ")")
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
        n = 0
        for n, dimension in enumerate(member.dimensions[:-1]):
            out(2 + n, f"{accessor} = []" if n == 0 else f"{accessor}.append([])")
            out(2 + n, f"for i{n} in range({size_of(dimension)}):")
            if n > 0:
                accessor += f"[i{n - 1}]"
        n = len(member.dimensions) - 1
        last = member.dimensions[-1]
        if member.type in STRUCT_FORMAT:
            accessor += " = " if n == 0 else ".append("
            decode_list(member, accessor, 2 + n, n == 0, last)
        else:
            if n == 0:
                out(2, f"{accessor} = []")
            else:
                out(2 + n, f"{accessor}.append ([])")
                accessor += f"[i{n - 1}]"
            out(2 + n, f"for i{n} in range({size_of(last)}):")
            decode_one(member, f"{accessor}.append(", n + 3, ")")
    flush_read()
    out(2, "return self")
    out(0)

    out(1, "@classmethod")
    out(1, "def _get_field_type(cls, field_name):")
    out(2, '"""Get the type for a field from annotations."""')
    out(2, "annotation = cls.__annotations__.get(field_name)")
    out(2, "if annotation is None:")
    out(3, "return None")
    out(2, "if isinstance(annotation, str):")
    out(3, "module = sys.modules[cls.__module__]")
    out(3, "if hasattr(module, annotation):")
    out(4, "return getattr(module, annotation)")
    out(3, "return None")
    out(2, "return annotation")
    out(0)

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
    out(1, "_packed_fingerprint = None")
    out(0)
    out(1, "@classmethod")
    out(1, "def _get_packed_fingerprint(cls):")
    out(2, "if cls._packed_fingerprint is None:")
    out(3, 'cls._packed_fingerprint = struct.pack(">Q", cls._get_hash_recursive([]))')
    out(2, "return cls._packed_fingerprint")
    out(0)
    out(1, "def get_hash(self):")
    out(2, '"""Get the LCM hash of the struct"""')
    out(2, 'return struct.unpack(">Q", cls._get_packed_fingerprint())[0]')
    out(0)
    return "\n".join(lines)


def _cache_dir() -> Path:
    base = os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache"
    return Path(base) / "dimos" / "lcm_msgs"


_GENERATOR_HASH = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()


def generated_source(lcm_file: Path) -> tuple[str, Path]:
    """The module source for lcm_file, and where it is cached (named by the .lcm and this generator)."""
    text = lcm_file.read_text()
    key = hashlib.sha256((_GENERATOR_HASH + text).encode()).hexdigest()[:16]
    cached = _cache_dir() / lcm_file.parent.name / f"{lcm_file.stem}_{key}.py"
    if cached.is_file():
        return cached.read_text(), cached
    struct = parse(text)
    if struct.name != lcm_file.stem or struct.package != lcm_file.parent.name:
        raise ImportError(f"{lcm_file} defines {struct.package}.{struct.name}")
    return emit(struct), cached


class _Package(importlib.abc.Loader):
    """A dimos/messages/<package> folder, as an empty package its types import under."""

    def exec_module(self, module: types.ModuleType) -> None:
        module.__path__ = []


class MessageFinder(importlib.abc.MetaPathFinder):
    """Imports <root>.<package>.<Type> from dimos/messages/<package>/<Type>.lcm."""

    def __init__(self, root: str) -> None:
        self.root = root

    def find_spec(self, fullname, path=None, target=None):  # type: ignore[no-untyped-def]
        parts = fullname.split(".")
        root = self.root.split(".")
        if parts[: len(root)] != root or len(parts) not in (len(root) + 1, len(root) + 2):
            return None
        relative = parts[len(root) :]
        if len(relative) == 1:
            if not (MESSAGES_DIR / relative[0]).is_dir():
                return None
            return importlib.machinery.ModuleSpec(fullname, _Package(), is_package=True)
        lcm_file = MESSAGES_DIR / relative[0] / f"{relative[1]}.lcm"
        if not lcm_file.is_file():
            return None
        source, cached = generated_source(lcm_file)
        try:
            if not cached.is_file():
                cached.parent.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(
                    "w", dir=cached.parent, suffix=".tmp", delete=False
                ) as f:
                    f.write(source)
                os.replace(f.name, cached)
        except OSError:
            # A read-only cache: compile in memory instead, every time.
            return importlib.util.spec_from_loader(fullname, _Source(source, str(lcm_file)))
        return importlib.util.spec_from_file_location(fullname, cached)


class _Source(importlib.abc.Loader):
    def __init__(self, source: str, origin: str) -> None:
        self.source, self.origin = source, origin

    def exec_module(self, module: types.ModuleType) -> None:
        exec(compile(self.source, self.origin, "exec"), module.__dict__)


# Every submodule comes from MessageFinder, never from the folder.
__path__.clear()
if not any(isinstance(f, MessageFinder) and f.root == __name__ for f in sys.meta_path):
    sys.meta_path.insert(0, MessageFinder(__name__))
