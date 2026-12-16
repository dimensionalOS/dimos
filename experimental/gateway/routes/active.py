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
import difflib
from functools import partial
from typing import Any

from fastapi import APIRouter, Request, Response
from fastapi.exceptions import RequestValidationError
from pydantic import BaseModel, JsonValue, ValidationError

from experimental.gateway import catalog, launches, responses
from experimental.gateway.launches import LaunchConfig
from experimental.gateway.live import NothingRunningError
from experimental.gateway.names import check_name
from experimental.gateway.routes.history import read_log
from experimental.gateway.state import ApiError, GatewayState, State

router = APIRouter(prefix="/active")


class LaunchRequest(BaseModel):
    """A blueprint or a module to launch, with all of its `config`: `{global, modules, secrets?}`."""

    blueprint: str | None = None
    module: str | None = None
    config: JsonValue = None

    def prepared(self) -> tuple[str, LaunchConfig]:
        if (self.blueprint is None) == (self.module is None):
            raise ApiError(400, "give exactly one of blueprint or module")
        name = check_name(self.module if self.blueprint is None else self.blueprint)
        return name, launches.parse(self.config)


class ExecRequest(BaseModel):
    args: list[str]


class CallRequest(BaseModel):
    args: list[JsonValue] = []
    kwargs: dict[str, JsonValue] = {}
    # seconds to wait for the answer; none: the RPC's own timeout
    timeout: float | None = None


def known_names(state: State) -> set[str] | None:
    """Names `dimos run` would accept; None (dimos decides) until a full scan of the checkout as it is now."""
    if state.listed is None:
        return None
    cache = state.scanner.cache()
    if cache is None or not cache.get("finished_at"):
        return None
    if cache.get("fingerprint") != state.scanner.current_fingerprint():
        return None
    names = {str(entry["name"]) for entry in state.listed}
    names.update(str(alias) for entry in state.listed for alias in entry.get("aliases") or [])
    # every registered module, including one whose import failed or timed out in the scan (a launch may still run it)
    names.update(str(name) for name in (cache.get("names") or {}).get("modules") or [])
    for record in catalog.modules(cache):
        names.update((str(record["name"]), str(record["class"])))
    return names


def check_known(state: State, name: str) -> None:
    """404 before anything is spawned when the checkout is known not to have `name`."""
    names = known_names(state)
    if names is None or name in names:
        return
    close = difflib.get_close_matches(name, sorted(names), n=3)
    hint = f"; did you mean {', '.join(close)}?" if close else ""
    raise ApiError(404, f"no blueprint or module {name}{hint}")


def listed_name(state: State, name: str) -> str:
    """A blueprint's alias launches it by its listed name (m20 runs as dimos-m20.m20), so the run carries the catalog's name."""
    return catalog.canonical_name(state.listed or [], name)


async def started(state: State, name: str, config: LaunchConfig) -> dict[str, Any]:
    await asyncio.to_thread(check_known, state, name)
    name = listed_name(state, name)
    launch = await asyncio.to_thread(launches.start, state.dimos_dir, name, config)
    # the run reads its code now, so the graph and config read it again too
    state.cache.forget_name(name)
    state.bus.launch(launch)
    return launch


async def running_id() -> str:
    run_id = (await asyncio.to_thread(launches.active))["runId"]
    if run_id is None:
        raise NothingRunningError()
    return str(run_id)


@router.get("", response_model=responses.Active)
async def active() -> dict[str, Any]:
    return await asyncio.to_thread(launches.active)


@router.get("/id", response_model=responses.ActiveId)
async def active_id() -> dict[str, Any]:
    return {"runId": await running_id()}


@router.get("/log", response_model=responses.RunLog)
async def active_log(
    state: GatewayState,
    after: int | None = None,
    level: str | None = None,
    q: str | None = None,
    limit: int | None = None,
) -> dict[str, Any]:
    return await read_log(state, await running_id(), after, level, q, limit)


@router.post("/launch", response_model=responses.Launch)
async def launch(state: GatewayState, request: LaunchRequest) -> dict[str, Any]:
    return await started(state, *request.prepared())


@router.post("/exec", response_model=responses.Launch)
async def exec_run(state: GatewayState, request: ExecRequest) -> dict[str, Any]:
    if not request.args:
        raise ApiError(400, "args must start with a blueprint or module name")
    name, *rest = request.args
    return await started(state, check_name(name), LaunchConfig(args=rest, exact=True))


def prepared(state: State, request: LaunchRequest) -> tuple[str, LaunchConfig]:
    name, config = request.prepared()
    return listed_name(state, name), config


@router.post("/relaunch", response_model=responses.Launch)
async def relaunch(state: GatewayState, request: LaunchRequest | None = None) -> dict[str, Any]:
    launch = await asyncio.to_thread(
        launches.relaunch,
        state.dimos_dir,
        partial(check_known, state),
        prepared(state, request) if request is not None else None,
    )
    if launch.get("blueprint"):
        state.cache.forget_name(str(launch["blueprint"]))
    state.bus.launch(launch)
    return launch


@router.post("/stop", response_model=responses.Stopped)
async def stop(state: GatewayState) -> dict[str, Any]:
    try:
        return {"output": await asyncio.to_thread(launches.stop)}
    finally:
        state.bus.launch(await asyncio.to_thread(launches.current_launch))


@router.get("/blueprint", response_model=responses.ActiveBlueprint)
async def blueprint(state: GatewayState) -> dict[str, Any]:
    now = await asyncio.to_thread(launches.active)
    if not now["running"]:
        raise NothingRunningError()
    launch = now["launch"]
    ours = launch is not None and launch["runId"] == now["runId"]
    modules = await asyncio.to_thread(state.live.modules, None)
    return {
        "name": now["blueprint"],
        "config": launch["config"] if ours else {"global": {}, "modules": {}},
        "modules": [live_module["id"] for live_module in modules],
    }


@router.get("/modules", response_model=responses.Instances)
async def modules(state: GatewayState) -> dict[str, Any]:
    return {"modules": await asyncio.to_thread(state.live.modules, state.scanner.cache())}


@router.get("/modules/{id}", response_model=responses.Instance)
async def module(state: GatewayState, id: str) -> dict[str, Any]:
    return await asyncio.to_thread(state.live.module, state.scanner.cache(), id)


@router.get("/modules/{id}/config", response_model=responses.ModuleConfig)
async def module_config(state: GatewayState, id: str) -> dict[str, Any]:
    return await asyncio.to_thread(state.live.config, id)


class RestartRequest(BaseModel):
    # config fields (name -> value) merged over the module's config before it's deployed again
    config: dict[str, JsonValue] | None = None
    reloadSource: bool = True


@router.post("/modules/{id}/restart", response_model=responses.ModuleAction)
async def restart_module(
    state: GatewayState, id: str, request: RestartRequest | None = None
) -> dict[str, Any]:
    request = request or RestartRequest()
    return await asyncio.to_thread(state.live.restart, id, request.config, request.reloadSource)


@router.post("/modules/{id}/stop", response_model=responses.ModuleAction)
async def stop_module(state: GatewayState, id: str) -> dict[str, Any]:
    return await asyncio.to_thread(state.live.unload, id)


@router.get("/modules/{id}/rpcs", response_model=responses.LiveRpcs)
async def module_rpcs(state: GatewayState, id: str) -> dict[str, Any]:
    found = await asyncio.to_thread(state.live.module, state.scanner.cache(), id)
    return {"rpcs": found["rpcs"]}


CBOR = "application/cbor"


@router.post(
    "/modules/{id}/rpcs/{name}",
    response_model=responses.CallResult,
    openapi_extra={
        "requestBody": {
            "content": {
                "application/json": {
                    "schema": {
                        "type": "object",
                        "properties": {
                            "args": {"type": "array", "items": {}},
                            "kwargs": {"type": "object"},
                            "timeout": {"type": ["number", "null"]},
                        },
                    }
                },
                CBOR: {"schema": {"type": "string", "format": "binary"}},
            }
        }
    },
    responses={200: {"content": {CBOR: {"schema": {"type": "string", "format": "binary"}}}}},
)
async def call(state: GatewayState, id: str, name: str, http: Request) -> Any:
    """Call an RPC. With `Content-Type: application/cbor`, the body and the answer are dimos's CBOR (messages as LCM)."""
    body = await http.body()
    if http.headers.get("content-type", "").partition(";")[0].strip() == CBOR:
        answer = await asyncio.to_thread(
            state.live.call_cbor, state.scanner.cache(), id, name, body
        )
        return Response(answer, media_type=CBOR)
    try:
        request = CallRequest.model_validate_json(body) if body else CallRequest()
    except ValidationError as error:
        raise RequestValidationError(error.errors(include_url=False))
    return await asyncio.to_thread(
        state.live.call,
        state.scanner.cache(),
        id,
        name,
        request.args,
        request.kwargs,
        request.timeout,
    )


@router.get("/modules/{id}/streams", response_model=responses.LiveStreams)
async def module_streams(state: GatewayState, id: str) -> dict[str, Any]:
    found = await asyncio.to_thread(state.live.module, None, id)
    return {"streams": found["streams"]}


# no timeout given: Dimos.peek_stream's own default
@router.get("/modules/{id}/streams/{name}/peek", response_model=responses.Peeked)
async def module_peek(
    state: GatewayState, id: str, name: str, timeout: float | None = None
) -> dict[str, Any]:
    return await asyncio.to_thread(state.live.peek, name, timeout, id)


@router.get("/skills", response_model=responses.Skills)
async def skills(state: GatewayState) -> dict[str, Any]:
    found = await asyncio.to_thread(state.live.modules, state.scanner.cache())
    return {"skills": [rpc for live_module in found for rpc in live_module["rpcs"] if rpc["skill"]]}


@router.get("/streams", response_model=responses.LiveStreams)
async def streams(state: GatewayState) -> dict[str, Any]:
    return {"streams": await asyncio.to_thread(state.live.streams)}


# no timeout given: Dimos.peek_stream's own default
@router.get("/streams/{name}/peek", response_model=responses.Peeked)
async def peek(state: GatewayState, name: str, timeout: float | None = None) -> dict[str, Any]:
    return await asyncio.to_thread(state.live.peek, name, timeout)


@router.get("/stats", response_model=responses.ProcessStats)
async def process_stats(state: GatewayState) -> dict[str, Any]:
    return await asyncio.to_thread(state.process_stats.snapshot)
