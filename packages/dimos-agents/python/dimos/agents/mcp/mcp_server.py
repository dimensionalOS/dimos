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
from __future__ import annotations

import asyncio
from collections.abc import AsyncGenerator, Awaitable, Callable
import concurrent.futures
import errno
import json
import os
import re
import socket
import time
from typing import TYPE_CHECKING, Any
from urllib.parse import urlparse
import uuid

from fastapi import FastAPI
from fastapi.responses import JSONResponse
from pydantic import Field
from starlette.requests import Request
from starlette.responses import Response, StreamingResponse
import uvicorn

from dimos.agents.annotation import skill
from dimos.agents.capabilities import CapabilityRegistry
from dimos.agents.mcp import tool_stream
from dimos.agents.mcp.arguments import require_tool_arguments
from dimos.agents.mcp.constants import DEFAULT_MCP_PORT, mcp_url
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.rpc_client import RpcCall
from dimos.core.transport_factory import make_transport
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.module import SkillInfo
    from dimos.core.module_events import ModuleEvent

logger = setup_logger()


_SSE_KEEPALIVE_INTERVAL = 20.0  # seconds

# How long a `tools/call` waits for a capability held by a short, self-completing
# (instant) skill before refusing. Well under the MCP client's 120s HTTP timeout.
# Background holders run until stopped, so they are never waited on (see
# `_can_wait` in `_handle_tools_call`).
DEFAULT_CAP_ACQUIRE_TIMEOUT = 30.0  # seconds

_LOCAL_ORIGIN = re.compile(r"^https?://(localhost|127\.0\.0\.1|\[::1\])(?::\d+)?$", re.IGNORECASE)
_LOOPBACK_HOSTS = frozenset({"localhost", "127.0.0.1", "::1"})
_WILDCARD_BINDS = frozenset({"", "0.0.0.0", "::", "[::]"})

app = FastAPI()
app.state.trusted_origins = []
app.state.listen_host = ""


def _cors_headers(origin: str) -> dict[str, str]:
    return {
        "access-control-allow-origin": origin,
        "access-control-allow-methods": "POST, GET",
        "access-control-allow-headers": "*",
        "vary": "Origin",
    }


@app.middleware("http")
async def _allow_local_cors(
    request: Request,
    call_next: Callable[[Request], Awaitable[Response]],
) -> Response:
    origin = request.headers.get("origin")
    host = request.headers.get("host")
    if request.method == "OPTIONS" and origin:
        if origin_allowed(origin, request_host=host):
            return Response(status_code=204, headers=_cors_headers(origin))
        return Response(status_code=403)
    response = await call_next(request)
    if origin and origin_allowed(origin, request_host=host):
        for key, value in _cors_headers(origin).items():
            response.headers.setdefault(key, value)
    return response


def origin_allowed(origin: str | None, *, request_host: str | None = None) -> bool:
    """Browser calls may read MCP from a loopback page, a listen address, or a trusted origin.

    Clients may send no Origin. Hostname and address lookup are not used.
    Same-origin pages must present a ``Host`` that the server actually listens on.
    """
    if origin is None or origin == "":
        return True
    if _LOCAL_ORIGIN.fullmatch(origin) is not None:
        return True
    if (
        request_host
        and _host_is_listen_address(request_host)
        and _origin_matches_host(origin, request_host)
    ):
        return True
    trusted = {str(item).rstrip("/").lower() for item in getattr(app.state, "trusted_origins", [])}
    return origin.rstrip("/").lower() in trusted


def _listen_hostnames() -> set[str]:
    hosts = set(_LOOPBACK_HOSTS)
    bind = str(getattr(app.state, "listen_host", "") or "").strip().lower()
    if bind.startswith("[") and bind.endswith("]"):
        bind = bind[1:-1]
    if bind and bind not in _WILDCARD_BINDS:
        hosts.add(bind)
    return hosts


def _hostname_from_host_header(request_host: str) -> str | None:
    host = request_host.strip()
    if not host:
        return None
    hostname = urlparse(f"//{host}").hostname
    return hostname.lower() if hostname else None


def _host_is_listen_address(request_host: str) -> bool:
    hostname = _hostname_from_host_header(request_host)
    return hostname is not None and hostname in _listen_hostnames()


def _origin_matches_host(origin: str, request_host: str) -> bool:
    parsed = urlparse(origin)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        return False
    return parsed.netloc.lower() == request_host.strip().lower()


def _reject_foreign_origin(request: Request) -> JSONResponse | None:
    if origin_allowed(request.headers.get("origin"), request_host=request.headers.get("host")):
        return None
    return JSONResponse(
        {"jsonrpc": "2.0", "id": None, "error": {"code": -32000, "message": "Origin not allowed"}},
        status_code=403,
    )


app.state.skills = []
app.state.skills_by_name = {}
app.state.rpc_calls = {}
app.state.sse_queues = []
app.state.event_loop = None
app.state.cap_registry = CapabilityRegistry()
app.state.cap_acquire_timeout = DEFAULT_CAP_ACQUIRE_TIMEOUT
app.state.starting_tools = set()


def _jsonrpc_result(req_id: Any, result: Any) -> dict[str, Any]:
    return {"jsonrpc": "2.0", "id": req_id, "result": result}


def _jsonrpc_result_text(req_id: Any, text: str) -> dict[str, Any]:
    return _jsonrpc_result(req_id, {"content": [{"type": "text", "text": text}]})


def _jsonrpc_tool_error(req_id: Any, text: str) -> dict[str, Any]:
    """Tool-call result flagged as failed (MCP ``isError``), with ``text`` as its content."""
    return _jsonrpc_result(req_id, {"content": [{"type": "text", "text": text}], "isError": True})


def _jsonrpc_error(req_id: Any, code: int, message: str) -> dict[str, Any]:
    return {"jsonrpc": "2.0", "id": req_id, "error": {"code": code, "message": message}}


def _handle_initialize(req_id: Any) -> dict[str, Any]:
    return _jsonrpc_result(
        req_id,
        {
            "protocolVersion": "2025-11-25",
            "capabilities": {"tools": {}, "logging": {}},
            "serverInfo": {"name": "dimensional", "version": "1.0.0"},
        },
    )


def _handle_tools_list(req_id: Any, skills: list[SkillInfo]) -> dict[str, Any]:
    tools = []

    for s in skills:
        schema = json.loads(s.args_schema)
        description = schema.pop("description", None)
        schema.pop("title", None)
        tool: dict[str, Any] = {"name": s.func_name, "inputSchema": schema}
        if description:
            tool["description"] = description
        if s.uses or s.lifecycle != "instant":
            tool["_meta"] = {
                "dimos/uses": list(s.uses),
                "dimos/lifecycle": s.lifecycle,
            }
        tools.append(tool)

    return _jsonrpc_result(req_id, {"tools": tools})


async def _handle_tools_call(
    req_id: Any, params: dict[str, Any], rpc_calls: dict[str, Any]
) -> dict[str, Any]:
    name = params.get("name", "")
    info = app.state.skills_by_name.get(name)
    if not info or not info.uses or info.lifecycle != "background":
        return await _dispatch_tool(req_id, params, rpc_calls)

    # Two concurrent RPCs can reach the worker in reverse acquisition order.
    # Allow takeover only once the first call has handed its token to the stream.
    starting: set[str] = app.state.starting_tools
    if name in starting:
        return _jsonrpc_tool_error(req_id, f"'{name}' is already starting. Retry after it returns.")
    starting.add(name)
    try:
        return await _dispatch_tool(req_id, params, rpc_calls)
    finally:
        starting.remove(name)


async def _dispatch_tool(
    req_id: Any, params: dict[str, Any], rpc_calls: dict[str, Any]
) -> dict[str, Any]:
    name = params.get("name", "")
    try:
        args: dict[str, Any] = require_tool_arguments(params.get("arguments", {}))
    except ValueError as error:
        return _jsonrpc_error(req_id, -32602, str(error))
    meta = params.get("_meta") or {}
    progress_token = meta.get("progressToken")

    rpc_call = rpc_calls.get(name)
    if rpc_call is None:
        logger.warning("MCP tool not found", tool=name)
        return _jsonrpc_tool_error(req_id, f"Tool not found: {name}")

    skill_info = app.state.skills_by_name.get(name)
    uses: list[str] = list(skill_info.uses) if skill_info is not None else []
    lifecycle = skill_info.lifecycle if skill_info is not None else "instant"
    cap_registry: CapabilityRegistry = app.state.cap_registry

    # A per-invocation token scopes the capability hold, so a stale invocation's
    # teardown can't release a hold that a newer same-tool invocation took over.
    acquire_token = uuid.uuid4().hex
    if uses:

        def _can_wait(holder: str) -> bool:
            # Wait only on instant holders; they release when they return.
            # Background holders run until explicitly stopped, so refuse instead
            # of blocking until the timeout.
            info = app.state.skills_by_name.get(holder)
            return (info.lifecycle if info is not None else "instant") != "background"

        # Run the (possibly blocking) acquire off the event loop so waiting for a
        # busy capability doesn't stall the server.
        conflict = await asyncio.get_event_loop().run_in_executor(
            None,
            lambda: cap_registry.acquire(
                uses,
                tool_name=name,
                token=acquire_token,
                timeout=app.state.cap_acquire_timeout,
                can_wait=_can_wait,
            ),
        )
        if conflict is not None:
            cap, holder = conflict
            logger.info(
                "MCP tool refused (capability busy)",
                tool=name,
                cap=cap,
                holder=holder,
                snapshot=cap_registry.snapshot(),
            )
            # A background holder has a stop tool to call; an instant holder is
            # waited on above, so reaching here means it outlasted the timeout.
            holder_info = app.state.skills_by_name.get(holder)
            holder_lifecycle = holder_info.lifecycle if holder_info is not None else "instant"
            if holder_lifecycle == "background":
                advice = "Call the appropriate stop tool first, then retry."
            else:
                advice = "It is taking longer than expected; wait a moment and then retry."
            return _jsonrpc_tool_error(
                req_id,
                f"Cannot start '{name}': capability '{cap}' is held by '{holder}'. {advice}",
            )

    logger.info("MCP tool call", tool=name, args=args, progress_token=progress_token)
    t0 = time.monotonic()

    # _mcp_context is a reserved kwarg consumed by the `@skill` wrapper; it never
    # reaches the user-visible skill signature. The caller's whole _meta rides
    # along as `meta`, so a skill can read who called it. The acquire token rides
    # along so a background skill's ToolStream can stamp it on its stop frame.
    call_kwargs = dict(args)
    mcp_context: dict[str, Any] = {"meta": meta}
    if progress_token is not None:
        mcp_context["progress_token"] = progress_token
    if uses:
        mcp_context["acquire_token"] = acquire_token
    call_kwargs["_mcp_context"] = mcp_context

    # Track whether we still hold the caps so we can release on failure even
    # for background skills. On success the background skill keeps them until
    # its tool-stream closes.
    caps_held = bool(uses)
    try:
        try:
            result = await asyncio.get_event_loop().run_in_executor(
                None, lambda: rpc_call(**call_kwargs)
            )
        except Exception as e:
            logger.exception("MCP tool error", tool=name, duration=f"{time.monotonic() - t0:.3f}s")
            return _jsonrpc_tool_error(
                req_id, f"Error running tool '{name}': {type(e).__name__}: {e}"
            )

        if lifecycle == "background":
            # Hand ownership of the caps off to the tool-stream lifecycle.
            caps_held = False
    finally:
        if caps_held:
            cap_registry.release_by_token(acquire_token)

    duration = f"{time.monotonic() - t0:.3f}s"
    response = str(result)[:200]

    if isinstance(result, SkillResult):
        content = result.agent_encode()
        structured = result.to_json()
        logger.info("MCP tool done", tool=name, duration=duration, response=response)
        try:
            # The response is rendered as strict JSON, which has no NaN or Infinity; the
            # text content tolerates them, so the call still answers with it alone.
            json.dumps(structured, allow_nan=False)
        except ValueError as e:
            logger.warning("MCP tool result has no strict JSON form", tool=name, error=str(e))
            return _jsonrpc_result(req_id, {"content": content})
        return _jsonrpc_result(req_id, {"content": content, "structuredContent": structured})

    if hasattr(result, "agent_encode"):
        logger.info("MCP tool done", tool=name, duration=duration, response=response)
        return _jsonrpc_result(req_id, {"content": result.agent_encode()})

    logger.info("MCP tool done", tool=name, duration=duration, response=response)
    return _jsonrpc_result_text(req_id, str(result))


async def handle_request(
    request: dict[str, Any],
    skills: list[SkillInfo],
    rpc_calls: dict[str, Any],
) -> dict[str, Any] | None:
    """Handle a single MCP JSON-RPC request.

    Returns None for JSON-RPC notifications (no ``id``), which must not
    receive a response.
    """
    method = request.get("method", "")
    params = request.get("params", {}) or {}
    req_id = request.get("id")

    # JSON-RPC notifications have no "id" -- the server must not reply.
    if "id" not in request:
        return None

    if method == "initialize":
        return _handle_initialize(req_id)
    if method == "tools/list":
        return _handle_tools_list(req_id, skills)
    if method == "tools/call":
        return await _handle_tools_call(req_id, params, rpc_calls)
    return _jsonrpc_error(req_id, -32601, f"Unknown: {method}")


@app.post("/mcp")
async def mcp_endpoint(request: Request) -> Response:
    rejected = _reject_foreign_origin(request)
    if rejected is not None:
        return rejected
    raw = await request.body()
    try:
        body = json.loads(raw)
    except Exception:
        logger.exception("POST /mcp JSON parse failed")
        return JSONResponse(
            {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}},
            status_code=400,
        )

    result = await handle_request(body, request.app.state.skills, request.app.state.rpc_calls)

    if result is None:
        return Response(status_code=204)
    return JSONResponse(result)


def _sse_frame(data: dict[str, Any]) -> str:
    """Format a JSON-RPC message as an SSE ``event: message`` frame."""
    return f"event: message\ndata: {json.dumps(data)}\n\n"


def _fan_out_to_sse_queues(msg: dict[str, Any]) -> None:
    """LCM subscriber callback: forward a tool-stream frame to every active SSE client.

    Also releases capabilities held by a background skill when its tool-stream
    closes (signaled by a ``dimos/tool_stopped`` frame).
    """
    if msg.get("method") == tool_stream.TOOL_STREAM_STOPPED_METHOD:
        params = msg.get("params") or {}
        token = params.get("token")
        if token:
            released = app.state.cap_registry.release_by_token(token)
            if released:
                logger.info(
                    "Capabilities released on tool-stream stop",
                    holder=params.get("tool_name"),
                    token=token,
                    released=released,
                )
    loop = app.state.event_loop
    if loop is None:
        return
    for queue in list(app.state.sse_queues):
        try:
            asyncio.run_coroutine_threadsafe(queue.put(msg), loop)
        except RuntimeError:
            pass


@app.get("/mcp")
async def mcp_sse_endpoint(request: Request) -> Response:
    """Persistent server-to-client SSE channel for MCP notifications.

    This is the Streamable-HTTP transport's out-of-band channel for
    server-initiated messages.  Every tool-stream update is fanned out here,
    so the subscription is live for the full client session and independent
    of any particular ``tools/call`` request.
    """
    rejected = _reject_foreign_origin(request)
    if rejected is not None:
        return rejected
    queue: asyncio.Queue[dict[str, Any] | None] = asyncio.Queue()
    # Remember the loop so the LCM subscriber (running on an LCM thread)
    # can schedule queue.put via run_coroutine_threadsafe.
    app.state.event_loop = asyncio.get_running_loop()
    app.state.sse_queues.append(queue)

    async def event_generator() -> AsyncGenerator[str, None]:
        try:
            # Initial comment flushes the response headers and unblocks
            # any synchronous client that's waiting on iter_lines().
            yield ": connected\n\n"
            while True:
                try:
                    msg = await asyncio.wait_for(queue.get(), timeout=_SSE_KEEPALIVE_INTERVAL)
                except asyncio.TimeoutError:
                    yield ": keepalive\n\n"
                    continue
                if msg is None:
                    return
                yield _sse_frame(msg)
        except asyncio.CancelledError:
            pass
        finally:
            try:
                app.state.sse_queues.remove(queue)
            except ValueError:
                pass

    return StreamingResponse(
        event_generator(),
        media_type="text/event-stream",
        headers={"Cache-Control": "no-cache", "Connection": "keep-alive"},
    )


class McpServerConfig(ModuleConfig):
    host: str = Field(default_factory=lambda m: m["g"].listen_host)
    port: int = Field(default=DEFAULT_MCP_PORT, ge=1, le=65535)
    trusted_origins: list[str] = Field(default_factory=list)


class McpServer(Module):
    config: McpServerConfig
    # Ready once the tools of the whole deployment are listed, and again each time the
    # list follows a module that started or went.
    ready_when_started = False
    _uvicorn_server: uvicorn.Server | None = None
    _serve_future: concurrent.futures.Future[None] | None = None
    _socket: socket.socket | None = None
    _bound_port: int | None = None
    _tool_stream_cleanup: Callable[[], None] | None = None

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # The skills of each running module that has any, by its RPC address.
        self._module_skills: dict[str, list[SkillInfo]] = {}
        # The modules of the deployment that have yet to start. Until they have, the
        # agent would get only some of the tools.
        self._unstarted = set(self.config.deployed_modules)
        self._ready_owed = False

    @rpc
    def build(self) -> None:
        super().build()
        # Before any module of the blueprint starts, so that their events come as they
        # are published. A watcher that joins later has to fetch them, which takes longer
        # than the first request of a client that was waiting for the blueprint.
        self.watch_modules(self._on_module_event)

    @rpc
    def start(self) -> None:
        super().start()
        app.state.trusted_origins = list(self.config.trusted_origins)
        app.state.listen_host = self.config.host
        self._start_server()
        self._tool_stream_cleanup = tool_stream.subscribe(_fan_out_to_sse_queues)

    @rpc
    def stop(self) -> None:
        if self._tool_stream_cleanup is not None:
            self._tool_stream_cleanup()
            self._tool_stream_cleanup = None

        for queue in list(app.state.sse_queues):
            try:
                queue.put_nowait(None)
            except Exception:
                pass
        app.state.sse_queues.clear()

        if self._uvicorn_server:
            self._uvicorn_server.should_exit = True
            loop = self._loop
            if loop is not None and self._serve_future is not None:
                self._serve_future.result(timeout=5.0)
            self._uvicorn_server = None
            self._serve_future = None
        if self._socket is not None:
            try:
                self._socket.close()
            except OSError:
                pass
            self._socket = None
        self._bound_port = None
        app.state.listen_host = ""
        super().stop()

    def _on_module_event(self, event: ModuleEvent) -> None:
        """Offer the skills of a module that started, and drop those of one that went."""
        if event.event == "module_started":
            skills = list(event.skills)
        elif event.gone:
            skills = []
        else:
            return
        # A module whose start failed is not waited for either.
        self._unstarted.discard(event.name)
        if skills != self._module_skills.get(event.rpc_name, []):
            if skills:
                self._module_skills[event.rpc_name] = skills
            else:
                del self._module_skills[event.rpc_name]
            # TODO: this is a bit hacky, also not thread-safe
            app.state.skills = [
                skill_info
                for module_skills in self._module_skills.values()
                for skill_info in module_skills
            ]
            app.state.skills_by_name = {
                skill_info.func_name: skill_info for skill_info in app.state.skills
            }
            app.state.rpc_calls = {
                skill_info.func_name: RpcCall(None, self.rpc, skill_info.func_name, rpc_name, [])
                for rpc_name, module_skills in self._module_skills.items()
                for skill_info in module_skills
            }
            self._ready_owed = True
        # This server has skills itself, so its own start makes the list change.
        if self._ready_owed and not self._unstarted:
            self._ready_owed = False
            self.announce_ready()

    @skill
    def server_status(self) -> str:
        """Get MCP server status: main process PID, deployed modules, and skill count."""
        from dimos.core.run_registry import get_most_recent

        skills: list[SkillInfo] = app.state.skills
        modules = list(dict.fromkeys(s.class_name for s in skills))
        entry = get_most_recent(domain_id=self.config.g.domain_id)
        pid = entry.pid if entry else os.getpid()
        return json.dumps(
            {
                "pid": pid,
                "modules": modules,
                "skills": [s.func_name for s in skills],
            }
        )

    @skill
    def list_modules(self) -> str:
        """List deployed modules and their skills."""
        skills: list[SkillInfo] = app.state.skills
        modules: dict[str, list[str]] = {}
        for s in skills:
            modules.setdefault(s.class_name, []).append(s.func_name)
        return json.dumps({"modules": modules})

    @skill
    def agent_send(self, message: str) -> str:
        """Send a message to the running DimOS agent over the active transport."""
        if not message:
            raise ValueError("Message cannot be empty")

        transport = make_transport("/human_input")
        try:
            transport.start()
            transport.publish(message)
            return f"Message sent to agent: {message[:100]}"
        finally:
            transport.stop()

    @rpc
    def mcp_url(self) -> str:
        """The HTTP endpoint for clients on this host."""
        return mcp_url(self.config.host, self._bound_port or self.config.port)

    def _bind_socket(self) -> socket.socket:
        infos = socket.getaddrinfo(self.config.host, self.config.port, type=socket.SOCK_STREAM)
        family, socktype, proto, _, sockaddr = infos[0]
        sock = socket.socket(family, socktype, proto)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(sockaddr)
            sock.listen(socket.SOMAXCONN)
            return sock
        except OSError as exc:
            sock.close()
            if exc.errno != errno.EADDRINUSE or "port" in self.config.model_fields_set:
                raise
        # Default port (9990) is held by another checkout/run; bind an ephemeral port so
        # parallel worktrees serve independent MCP endpoints recorded in their RunEntry.
        fallback = socket.socket(family, socktype, proto)
        fallback.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            fallback.bind((sockaddr[0], 0))
            fallback.listen(socket.SOMAXCONN)
        except BaseException:
            fallback.close()
            raise
        logger.info(
            "Default MCP port busy; bound fallback port",
            requested_port=self.config.port,
            port=fallback.getsockname()[1],
        )
        return fallback

    def _start_server(self) -> None:
        sock = self._bind_socket()
        self._socket = sock
        self._bound_port = int(sock.getsockname()[1])
        config = uvicorn.Config(
            app,
            host=self.config.host,
            port=self._bound_port,
            log_level="warning",
            access_log=False,
        )
        server = uvicorn.Server(config)
        self._uvicorn_server = server
        loop = self._loop
        assert loop is not None
        self._serve_future = asyncio.run_coroutine_threadsafe(server.serve(sockets=[sock]), loop)
