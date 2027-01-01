# Copyright 2026-2027 Dimensional Inc.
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
from collections import defaultdict
import hashlib
import importlib
import inspect
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Any

import dimos
from experimental.gateway.errors import ApiError

if sys.version_info >= (3, 13):
    from typing import is_protocol
else:
    from typing_extensions import is_protocol

RUNTIME_FILE = Path(__file__).parent / "assets" / "msgs" / "runtime.ts"


def dimos_files(pattern: str) -> list[tuple[str, Path]]:
    """The dimos files that match, from every source folder, each with its path as imported."""
    return sorted(
        (f"dimos/{path.relative_to(folder).as_posix()}", path)
        for folder in map(Path, dimos.__path__)
        for path in folder.glob(pattern)
    )


def message_classes() -> list[tuple[str, type[Any]]]:
    found = []
    for file, path in dimos_files("msgs/**/*.py"):
        if path.name.startswith("test_") or path.name == "__init__.py":
            continue
        # The generated raw/ classes back the dimos ones; codegen/ is the tool that writes them.
        if file.split("/")[2] in ("raw", "codegen"):
            continue
        module_name = file.removesuffix(".py").replace("/", ".")
        module = importlib.import_module(module_name)
        for name, value in vars(module).items():
            if (
                inspect.isclass(value)
                and value.__module__ == module_name
                and callable(getattr(value, "lcm_encode", None))
                and not is_protocol(value)
            ):
                found.append((f"{file}:{name}", value))
    return found


def scan() -> tuple[dict[str, dict[str, Any]], dict[str, str]]:
    """Every message type's LCM schema, and why each type without one has none."""
    from dimos.web.lcm_codec import export_schema, schema_class_for

    schemas: dict[str, dict[str, Any]] = {}
    missing: dict[str, str] = {}
    for where, cls in message_classes():
        type_name = getattr(cls, "msg_name", None) or cls.__name__
        try:
            schema = export_schema(schema_class_for(cls))
        except ValueError as error:
            missing[type_name] = f"{error} [{where}]"
            continue
        multi = [
            f"{struct}.{field}"
            for struct, rows in schema["structs"].items()
            for field, _, dims in rows
            if dims is not None and len(dims) > 1
        ]
        if multi:
            missing[type_name] = (
                f"multi-dimensional arrays aren't supported ({', '.join(multi)}) [{where}]"
            )
            continue
        schemas[schema["type"]] = schema
    return schemas, {name: why for name, why in sorted(missing.items()) if name not in schemas}


def generate_ts(schemas: dict[str, dict[str, Any]], missing: dict[str, str]) -> str:
    structs: dict[str, list[list[Any]]] = {}
    for schema in schemas.values():
        for name, rows in schema["structs"].items():
            if structs.setdefault(name, rows) != rows:
                raise ValueError(f"two schemas define the struct {name} differently")
    structs = dict(sorted(structs.items()))
    types = {name: schemas[name]["fp"] for name in sorted(schemas)}
    package_names = ", ".join(sorted({name.split(".")[0] for name in types}))
    return f"""import {{ createRegistry, packages }} from {json.dumps(RUNTIME_FILE.as_uri())}
const STRUCTS = {json.dumps(structs)}
const TYPES = {json.dumps(types)}
const registry = createRegistry(STRUCTS, TYPES, {json.dumps(missing)})
export {{ createRegistry }}
export const {{ decode, decodeChannel, decodeMessage, typeOfChannel, lookup, register, getTypeNames, getMissingTypes }} = registry
export const {{ {package_names} }} = packages(TYPES, registry.lookup)
"""


TS_SCALARS = {"string": "string", "boolean": "boolean", "int64_t": "bigint"}
TS_ARRAYS = {
    "byte": "Uint8Array",
    "int8_t": "Int8Array",
    "int16_t": "Int16Array",
    "int32_t": "Int32Array",
    "int64_t": "BigInt64Array",
    "float": "Float32Array",
    "double": "Float64Array",
}


def generate_dts(schemas: dict[str, dict[str, Any]], missing: dict[str, str]) -> str:
    """Types for msgs.js: one interface per struct, as the decoder returns it."""
    structs = {
        name: rows for schema in schemas.values() for name, rows in schema["structs"].items()
    }
    by_package: dict[str, list[str]] = defaultdict(list)
    for name, rows in sorted(structs.items()):
        package, short = name.split(".")
        fields = []
        for field, kind, dims in rows:
            scalar = kind if "." in kind else TS_SCALARS.get(kind, "number")
            if dims is not None:
                scalar = TS_ARRAYS.get(kind) or f"{scalar}[]"
            fields.append(f"        {field}: {scalar}\n")
        by_package[package].append(f"    export interface {short} {{\n{''.join(fields)}    }}\n")
        if name in schemas:
            by_package[package].append(f"    export const {short}: MsgType<{short}>\n")
    namespaces = "".join(
        f"export namespace {package} {{\n{''.join(lines)}}}\n"
        for package, lines in by_package.items()
    )
    return f"""// generated by experimental/gateway/msgs.py from dimos/msgs
// no LCM schema, so not here: {", ".join(missing) or "none"}
export interface MsgType<T = Record<string, unknown>> {{
    readonly name: string
    readonly fingerprint: string | null
    decode(bytes: Uint8Array): T
    encode(value: unknown): Uint8Array
    zenohKey(topic: string): string
    lcmChannel(topic: string): string
}}
export type LcmField = [name: string, type: string, dims: (number | string)[] | null]
export interface Registry {{
    decode(bytes: Uint8Array): unknown
    decodeChannel(channel: string, bytes: Uint8Array): unknown
    decodeMessage(message: {{ key: string; bytes: Uint8Array; kind?: string }}): unknown
    typeOfChannel(channel: string): string | undefined
    lookup(name: string): MsgType<unknown>
    register<T = unknown>(
        name: string,
        fingerprint: string | null,
        decodeFn: (bytes: Uint8Array) => T,
        encodeFn?: (value: unknown) => Uint8Array,
    ): MsgType<T>
    getTypeNames(): string[]
    getMissingTypes(): Record<string, string>
}}
/** a registry of its own: `structs` holds each struct's fields, `types` each type's fingerprint, `missing` why a type has none */
export function createRegistry(
    structs: Record<string, LcmField[]>,
    types: Record<string, string>,
    missing: Record<string, string>,
): Registry
export function decode(bytes: Uint8Array): unknown
export function decodeChannel(channel: string, bytes: Uint8Array): unknown
export function decodeMessage(message: {{ key: string; bytes: Uint8Array; kind?: string }}): unknown
export function typeOfChannel(channel: string): string | undefined
export function lookup(name: string): MsgType<unknown>
export function register<T = unknown>(
    name: string,
    fingerprint: string | null,
    decodeFn: (bytes: Uint8Array) => T,
    encodeFn?: (value: unknown) => Uint8Array,
): MsgType<T>
export function getTypeNames(): string[]
export function getMissingTypes(): Record<string, string>
{namespaces}"""


def sdk_decoder() -> Path:
    from dimos.web.relay_bridge.locate import find_web_dir

    return find_web_dir() / "sdk" / "src" / "decoders" / "lcm.ts"


def bundle_js(ts_text: str) -> str:
    from dimos.utils.deno import ensure_deno

    with tempfile.TemporaryDirectory() as tmp:
        source, target, config = (
            Path(tmp) / "msgs.ts",
            Path(tmp) / "msgs.js",
            Path(tmp) / "deno.json",
        )
        source.write_text(ts_text)
        config.write_text(json.dumps({"imports": {"lcm-decoder": sdk_decoder().as_uri()}}))
        subprocess.run(
            [
                str(ensure_deno()),
                "bundle",
                "--quiet",
                "--platform=browser",
                "--format=esm",
                f"--config={config}",
                "-o",
                str(target),
                str(source),
            ],
            check=True,
            capture_output=True,
            cwd=tmp,
        )
        return target.read_text()


def sources_hash() -> str:
    digest = hashlib.sha256()
    sources = [(path.name, path) for path in (Path(__file__), RUNTIME_FILE, sdk_decoder())]
    # The msgs files include the generated msgs/raw.
    sources += dimos_files("web/lcm_codec.py") + dimos_files("msgs/**/*.py")
    for name, path in sources:
        digest.update(f"\0{name}\0".encode() + path.read_bytes())
    return digest.hexdigest()[:16]


_build_lock = asyncio.Lock()


async def built_js(cache_dir: Path) -> Path:
    """msgs.js for this checkout's messages, built on first ask and kept until a message changes."""
    target = cache_dir / f"msgs-{await asyncio.to_thread(sources_hash)}.js"
    async with _build_lock:
        if target.is_file():
            return target
        cache_dir.mkdir(parents=True, exist_ok=True)
        # a child process, so importing every message type doesn't stay in the gateway's memory
        child = await asyncio.create_subprocess_exec(
            sys.executable,
            "-m",
            "experimental.gateway.msgs",
            str(target),
            cwd=Path(__file__).parents[2],
            stdout=asyncio.subprocess.DEVNULL,
            stderr=asyncio.subprocess.PIPE,
        )
        _, err = await child.communicate()
        if child.returncode != 0:
            raise ApiError(
                503,
                f"building msgs.js failed: {err.decode(errors='replace').strip() or 'no output'}",
            )
        for old in cache_dir.glob("msgs-*"):
            if old.name.split(".")[0] != target.stem:
                old.unlink(missing_ok=True)
    return target


if __name__ == "__main__":
    schemas, missing = scan()
    for type_name, why in missing.items():
        print(f"no LCM schema: {type_name}: {why}", file=sys.stderr)
    out = Path(sys.argv[1])
    types = out.with_suffix(".d.ts")
    types.write_text(generate_dts(schemas, missing))
    partial = out.with_suffix(".partial")
    partial.write_text(bundle_js(generate_ts(schemas, missing)))
    partial.replace(out)
