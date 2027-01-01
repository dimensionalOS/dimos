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
import base64
from http import HTTPStatus
import json
import mimetypes
from pathlib import Path
from typing import Annotated, Any, Literal

from fastapi import APIRouter, Query, Response

from experimental.gateway import catalog, composition, constants, introspect, launches, responses
from experimental.gateway.names import check_name
from experimental.gateway.state import ApiError, GatewayState, State

router = APIRouter(prefix="/catalog")


def picked(answer: dict[str, Any], fields: str | None) -> dict[str, Any]:
    return catalog.pick(answer, fields)


async def listed(state: State) -> list[dict[str, Any]]:
    # the watcher lists at start, and a request before that lists for itself: the names are the served checkout's,
    # and this process has only the packages of the gateway
    if state.listed is None:
        try:
            return await state.list_blueprints()
        except introspect.IntrospectError as error:
            # no earlier listing to answer with: an empty one would say the checkout has no blueprints
            raise ApiError(500, str(error))
    return state.listed or []


async def blueprint_list(state: State) -> list[dict[str, Any]]:
    entries = await listed(state)
    notes = await asyncio.to_thread(
        catalog.notes_for, state.dimos_dir, [entry["name"] for entry in entries]
    )
    return catalog.blueprints(entries, state.scanner.cache(), notes)


async def find_blueprint(state: State, name: str) -> dict[str, Any]:
    """A blueprint the gateway's checkout has, or one running from another checkout."""
    check_name(name)
    found = next(
        (candidate for candidate in await blueprint_list(state) if candidate["name"] == name), None
    )
    if found is None and await asyncio.to_thread(running_source, state, name) is not None:
        found = catalog.blueprints([{"name": name}], None, {"robots": {}})[0]
    if found is None:
        raise ApiError(404, f"no blueprint {name}")
    return found


async def check_blueprint(state: State, name: str) -> None:
    """find_blueprint's 404 without building every blueprint's catalog entry (notes_for alone is ~1.5 s on the M20)."""
    check_name(name)
    if (
        not await has_locally(state, name)
        and await asyncio.to_thread(running_source, state, name) is None
    ):
        raise ApiError(404, f"no blueprint {name}")


async def has_locally(state: State, name: str) -> bool:
    return any(entry["name"] == name for entry in await listed(state))


def running_source(state: State, name: str) -> launches.RunSource | None:
    """Where the live run of this blueprint came from, when that isn't the gateway's checkout."""
    run = launches.run_of(name)
    source = launches.run_source(str(run["run_id"])) if run else None
    if source is None or source.checkout.resolve() == state.dimos_dir.resolve():
        return None
    return source


async def from_run_checkout(state: State, args: list[str], local: bool) -> dict[str, Any]:
    """Introspect from the checkout the live run came from (falling back to the gateway's when it has the blueprint)."""
    source = await asyncio.to_thread(running_source, state, args[1])
    if source is None:
        return {**await state.introspected(args), "checkout": None, "checkoutError": None}
    try:
        found = await state.introspected(args, source=source)
        return {**found, "checkout": str(source.checkout), "checkoutError": None}
    except ApiError as error:
        failed = f"reading it from {source.checkout} failed: {error}"
        if not local:
            raise ApiError(500, failed)
        return {**await state.introspected(args), "checkout": None, "checkoutError": failed}


async def scan(state: State) -> dict[str, Any]:
    return await asyncio.to_thread(state.scanner.snapshot)


@router.get("", response_model=responses.Catalog)
async def everything(
    state: GatewayState,
    module: str | None = None,
    blueprint: str | None = None,
    fields: str | None = None,
) -> dict[str, Any]:
    entries = await listed(state)
    notes = await asyncio.to_thread(
        catalog.notes_for, state.dimos_dir, [entry["name"] for entry in entries]
    )
    cache = state.scanner.cache()
    blueprints, modules = catalog.blueprints(entries, cache, notes), catalog.modules(cache, notes)
    if blueprint is not None:
        blueprints = [entry for entry in blueprints if entry["name"] == blueprint]
        names = {name for entry in blueprints for name in entry["modules"]}
        modules = [entry for entry in modules if entry["name"] in names]
    if module is not None:
        modules = [entry for entry in modules if module in (entry["name"], entry["class"])]
        names = {entry["name"] for entry in modules}
        blueprints = [entry for entry in blueprints if names & set(entry["modules"])]
    kept = {entry["name"] for entry in modules}
    answer = {
        "blueprints": blueprints,
        "modules": modules,
        "rpcs": [rpc_record for rpc_record in catalog.rpcs(cache) if rpc_record["module"] in kept],
        "robots": catalog.robot_list(notes),
        "types": notes.get("types", {}),
        "abilities": notes.get("abilities", {}),
        "errors": catalog.errors(cache),
        "scan": await scan(state),
    }
    return picked(answer, fields)


@router.post("/scan", status_code=202, response_model=responses.ScanStarted)
async def scan_all(
    state: GatewayState, timeout: float = constants.SCAN_ITEM_TIMEOUT_S
) -> dict[str, Any]:
    # an asked-for rescan also rereads what was introspected (a blueprint's config defaults)
    state.cache = introspect.Cache()
    return {"job": state.scanner.start("requested", timeout).id}


@router.post("/scan/blueprints/{name}", status_code=202, response_model=responses.ScanStarted)
async def scan_blueprint(
    state: GatewayState, name: str, timeout: float = constants.SCAN_ITEM_TIMEOUT_S
) -> dict[str, Any]:
    await check_blueprint(state, name)
    state.cache = introspect.Cache()
    return {"job": state.scanner.start_one(name, timeout).id}


@router.get("/blueprints", response_model=responses.BlueprintList)
async def blueprints(state: GatewayState, fields: str | None = None) -> dict[str, Any]:
    return picked({"blueprints": await blueprint_list(state), "scan": await scan(state)}, fields)


@router.get(
    "/blueprints/{name}", response_model=responses.BlueprintDetail, openapi_extra={"x-slow": True}
)
async def blueprint(
    state: GatewayState,
    name: str,
    fields: str | None = None,
    format: Literal["yaml", "json"] = "yaml",
) -> dict[str, Any]:
    """`composition_yaml`: the blueprint as its code wrote it, a repeated part written once; `?format=json`: `composition`."""
    found = await find_blueprint(state, name)
    wanted = {field.strip().split(".")[0] for field in fields.split(",")} if fields else None
    if wanted is None or wanted & {
        "file",
        "line",
        "modules",
        "composition",
        "composition_yaml",
        "checkout",
        "checkoutError",
    }:
        found.update(
            await from_run_checkout(state, ["blueprint", name], await has_locally(state, name))
        )
        found.pop("config", None)
        tree = found.pop("composition", None)
        if tree is not None:
            # its choices are in the tree, where they're written; the catalog list keeps the labelled ones
            found.pop("choices", None)
            if format == "json":
                found["composition"] = tree
            else:
                found["composition_yaml"] = await asyncio.to_thread(composition.to_yaml, tree)
    return picked(found, fields)


@router.get("/blueprints/{name}/source", response_model=responses.SourceFile)
async def blueprint_source(state: GatewayState, name: str) -> dict[str, Any]:
    await check_blueprint(state, name)
    found = await from_run_checkout(state, ["source", name], await has_locally(state, name))
    return await read_source(state, found, name, found)


@router.get(
    "/blueprints/{name}/config",
    response_model=responses.BlueprintSchema,
    openapi_extra={"x-slow": True},
)
async def blueprint_config(state: GatewayState, name: str) -> Any:
    await check_blueprint(state, name)
    found = await from_run_checkout(state, ["config", name], await has_locally(state, name))
    found.pop("checkout")
    found.pop("checkoutError")
    return found


@router.get(
    "/blueprints/{name}/graph",
    response_model=responses.BlueprintGraph,
    openapi_extra={"x-slow": True},
)
async def blueprint_graph(
    state: GatewayState,
    name: str,
    choice: Annotated[list[str] | None, Query()] = None,
) -> dict[str, Any]:
    """The graph ?choice=<id>=<value> picks resolve to (other choices at their defaults)."""
    await check_blueprint(state, name)
    picks: dict[str, str] = {}
    for pick in choice or []:
        choice_id, equals, value = pick.partition("=")
        if not equals or not choice_id or choice_id in picks:
            raise ApiError(
                HTTPStatus.BAD_REQUEST, f"choice {pick!r}: give each choice once, as <id>=<value>"
            )
        picks[choice_id] = value
    found: dict[str, Any] = await state.introspected(["graph", name], {"picks": picks})
    if "refused" in found:
        raise ApiError(HTTPStatus.BAD_REQUEST, found["refused"])
    return found


async def find_module(state: State, name: str) -> dict[str, Any]:
    check_name(name)
    found = next(
        (
            candidate
            for candidate in catalog.modules(state.scanner.cache())
            if name in (candidate["name"], candidate["class"])
        ),
        None,
    )
    if found is None:
        raise ApiError(404, f"no module {name} in the last scan")
    return found


async def importable_module(state: State, name: str) -> dict[str, Any]:
    found = await find_module(state, name)
    if "<locals>" in found["class"]:
        raise ApiError(
            404, f"{found['class']} is defined inside a function, so it can't be loaded on its own"
        )
    return found


@router.get("/config", response_model=responses.GlobalConfig)
async def global_config() -> dict[str, Any]:
    from dimos.core.global_config import GlobalConfig

    defaults = {
        key: json.loads(json.dumps(field.default, default=str))
        for key, field in GlobalConfig.model_fields.items()
        if field.default_factory is None
    }
    schema = GlobalConfig.model_json_schema()
    names = [*GlobalConfig.model_fields, *schema.get("properties", {})]
    return {
        "schema": schema,
        "defaults": defaults,
        "secrets": sorted({key for key in names if introspect.is_secret_name(key)}),
    }


@router.get("/modules", response_model=responses.ModuleList)
async def modules(state: GatewayState, fields: str | None = None) -> dict[str, Any]:
    entries = await listed(state)
    notes = await asyncio.to_thread(
        catalog.notes_for, state.dimos_dir, [entry["name"] for entry in entries]
    )
    return picked(
        {"modules": catalog.modules(state.scanner.cache(), notes), "scan": await scan(state)},
        fields,
    )


@router.get(
    "/modules/{name}", response_model=responses.ModuleDetail, openapi_extra={"x-slow": True}
)
async def module(state: GatewayState, name: str) -> dict[str, Any]:
    found = await importable_module(state, name)
    detail = await state.introspected(["module", found["class"]])
    return {
        **found,
        **{key: detail[key] for key in ("rpcs", "file", "line", "build") if key in detail},
    }


async def hardware_module(state: State, name: str) -> dict[str, Any]:
    found = await importable_module(state, name)
    if "hardware" not in found.get("traits", []):
        raise ApiError(HTTPStatus.NOT_FOUND, f"{name} is not a hardware module")
    return found


@router.get(
    "/modules/{name}/base_usd", response_model=responses.BaseUsd, openapi_extra={"x-slow": True}
)
async def module_base_usd(state: GatewayState, name: str) -> Any:
    found = await hardware_module(state, name)
    return await state.introspected(["base_usd", found["class"]])


@router.get(
    "/modules/{name}/hardware_files",
    response_model=responses.HardwareFiles,
    openapi_extra={"x-slow": True},
)
async def module_hardware_files(
    state: GatewayState, name: str, path: Annotated[list[str], Query()]
) -> Any:
    """Several files base_usd names, base64, from one introspection; null for a name it doesn't have."""
    found = await hardware_module(state, name)
    return await state.introspected(["hardware_files", found["class"], *path])


@router.get(
    "/modules/{name}/hardware_files/{path:path}",
    response_class=Response,
    responses={200: {"content": {"application/octet-stream": {}}}},
    openapi_extra={"x-slow": True},
)
async def module_hardware_file(state: GatewayState, name: str, path: str) -> Response:
    """A file base_usd names, by that name; 404 for any other."""
    found = await hardware_module(state, name)
    data = (await state.introspected(["hardware_files", found["class"], path]))["files"][path]
    if data is None:
        raise ApiError(HTTPStatus.NOT_FOUND, f"{name}'s USD names no file {path}")
    return Response(
        base64.b64decode(data),
        media_type=mimetypes.guess_type(path)[0] or "application/octet-stream",
    )


@router.get(
    "/modules/{name}/config", response_model=responses.ModuleSchema, openapi_extra={"x-slow": True}
)
async def module_config(state: GatewayState, name: str) -> Any:
    found = await importable_module(state, name)
    return await state.introspected(["module_config", found["class"]])


@router.get("/modules/{name}/source", response_model=responses.SourceFile)
async def module_source(
    state: GatewayState, name: str, blueprint: str | None = None
) -> dict[str, Any]:
    """With `blueprint`, the module as that blueprint runs it: from the checkout its live run came from."""
    if blueprint is None:
        found = await importable_module(state, name)
        detail = await state.introspected(["module", found["class"]])
        return await read_source(state, {"checkout": None}, name, detail)
    await check_blueprint(state, blueprint)
    found = await from_run_checkout(
        state, ["blueprint", blueprint], await has_locally(state, blueprint)
    )
    # the catalog's name for it (go2-connection) as well as its name in the blueprint (go2connection) or its class
    listed = next((c for c in catalog.modules(state.scanner.cache()) if c["name"] == name), None)
    names = {name, listed["class"]} if listed else {name}
    module = next(
        (entry for entry in found.get("modules") or [] if names & {entry["name"], entry["class"]}),
        None,
    )
    if module is None:
        raise ApiError(404, f"no module {name} in {blueprint}")
    return await read_source(state, found, name, module)


async def read_source(
    state: State, read: dict[str, Any], name: str, where: dict[str, Any]
) -> dict[str, Any]:
    """`where`'s file, from the checkout `read` came from (the gateway's when it says none): only a .py inside it."""
    root = Path(read["checkout"] or state.dimos_dir).resolve()
    file = where.get("file")
    path = (root / file).resolve() if file else None
    if path is None or path.suffix != ".py" or not path.is_relative_to(root):
        raise ApiError(404, f"{name} has no .py file in the dimos checkout ({file})")
    if not path.is_file():
        raise ApiError(404, f"no such file: {file}")
    text = await asyncio.to_thread(path.read_text, "utf-8", "replace")
    return {"name": name, "file": file, "line": where.get("line"), "text": text}


@router.get("/rpcs", response_model=responses.CatalogRpcs)
async def rpcs(
    state: GatewayState, namespace: str | None = None, fields: str | None = None
) -> dict[str, Any]:
    found = catalog.rpcs(state.scanner.cache(), namespace)
    return picked({"rpcs": found, "scan": await scan(state)}, fields)


@router.get("/rpcs/{module}/{name}", response_model=responses.CatalogRpc)
async def rpc(
    state: GatewayState, module: str, name: str, namespace: str | None = None
) -> dict[str, Any]:
    wanted = f"{namespace}/{module}" if namespace else module
    for found in catalog.rpcs(state.scanner.cache(), namespace):
        if found["name"] == name and found["module"] in (module, wanted):
            return found
    raise ApiError(404, f"no RPC {module}/{name} in the last scan")


@router.get("/robots", response_model=responses.Robots)
async def robots(state: GatewayState, fields: str | None = None) -> dict[str, Any]:
    entries = await listed(state)
    notes = await asyncio.to_thread(
        catalog.notes_for, state.dimos_dir, [entry["name"] for entry in entries]
    )
    return picked({"types": notes.get("types", {}), "robots": catalog.robot_list(notes)}, fields)


@router.get("/msgs/{name}", response_model=responses.MessageType)
async def message_type(name: str) -> dict[str, Any]:
    check_name(name)
    return {"name": name, "definition": None}
