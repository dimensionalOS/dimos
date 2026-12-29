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
import errno
import json
import socket
import threading
from typing import Any
from unittest.mock import MagicMock

from fastapi.testclient import TestClient
import pytest
from starlette.datastructures import State

from dimos.agents.capabilities import CapabilityRegistry
from dimos.agents.mcp.mcp_server import McpServer, app, handle_request, origin_allowed
from dimos.agents.skill_result import SkillResult
from dimos.core.module import SkillInfo


def _make_rpc_calls(
    skills: list[SkillInfo], call_results: dict[str, object]
) -> dict[str, MagicMock]:
    """Create mock RPC calls for the given skills."""
    rpc_calls: dict[str, MagicMock] = {}
    for skill in skills:
        mock_call = MagicMock()
        if skill.func_name in call_results:
            mock_call.return_value = call_results[skill.func_name]
        else:
            mock_call.return_value = None
        rpc_calls[skill.func_name] = mock_call
    return rpc_calls


def test_mcp_origin_allows_local_pages_and_clients_without_origin() -> None:
    assert origin_allowed(None) is True
    assert origin_allowed("http://127.0.0.1:9990") is True
    assert origin_allowed("http://localhost:3000") is True
    assert origin_allowed("https://example.com") is False


def test_mcp_origin_rejects_hostname_pages_and_keeps_trusted_origins() -> None:
    assert origin_allowed("http://robot.example:3000") is False
    assert origin_allowed("http://192.168.1.20:9990") is False
    assert origin_allowed("http://192.168.1.20:9990", request_host="192.168.1.20:9990") is False
    assert origin_allowed("https://evil.example", request_host="evil.example") is False
    assert origin_allowed("http://evil.com:9990", request_host="evil.com:9990") is False
    previous_listen = str(getattr(app.state, "listen_host", "") or "")
    app.state.listen_host = "192.168.1.20"
    try:
        assert origin_allowed("http://192.168.1.20:9990", request_host="192.168.1.20:9990") is True
        assert origin_allowed("http://evil.com:9990", request_host="evil.com:9990") is False
    finally:
        app.state.listen_host = previous_listen
    assert origin_allowed("https://example.com") is False
    previous = list(getattr(app.state, "trusted_origins", []))
    app.state.trusted_origins = ["https://cockpit.example"]
    try:
        assert origin_allowed("https://cockpit.example") is True
        assert origin_allowed("https://other.example") is False
    finally:
        app.state.trusted_origins = previous


def test_mcp_http_origin_guard_allows_loopback_and_rejects_foreign_pages() -> None:
    client = TestClient(app)
    init = {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {}}
    loopback = client.post(
        "/mcp",
        json=init,
        headers={"Origin": "http://127.0.0.1:9990", "Host": "127.0.0.1:9990"},
    )
    assert loopback.status_code == 200
    assert loopback.headers.get("access-control-allow-origin") == "http://127.0.0.1:9990"
    foreign = client.post(
        "/mcp",
        json=init,
        headers={"Origin": "https://evil.example", "Host": "127.0.0.1:9990"},
    )
    assert foreign.status_code == 403
    preflight = client.options(
        "/mcp",
        headers={"Origin": "http://127.0.0.1:9990", "Host": "127.0.0.1:9990"},
    )
    assert preflight.status_code == 204
    denied = client.options(
        "/mcp",
        headers={"Origin": "https://evil.example", "Host": "127.0.0.1:9990"},
    )
    assert denied.status_code == 403
    rebound = client.post(
        "/mcp",
        json=init,
        headers={"Origin": "http://evil.com:9990", "Host": "evil.com:9990"},
    )
    assert rebound.status_code == 403
    rebound_preflight = client.options(
        "/mcp",
        headers={"Origin": "http://evil.com:9990", "Host": "evil.com:9990"},
    )
    assert rebound_preflight.status_code == 403


def test_mcp_origin_check_does_not_resolve_hostnames(mocker: pytest.MockFixture) -> None:
    resolve = mocker.patch("socket.getaddrinfo", side_effect=AssertionError("dns"))
    hostname = mocker.patch("socket.gethostname", side_effect=AssertionError("hostname"))
    assert origin_allowed("http://robot.local:3000") is False
    assert origin_allowed("http://127.0.0.1:9990") is True
    resolve.assert_not_called()
    hostname.assert_not_called()


def test_explicit_port_in_use_fails_without_fallback() -> None:
    with socket.create_server(("127.0.0.1", 0)) as occupied:
        host, port = occupied.getsockname()
        server = McpServer(host=host, port=port)
        try:
            with pytest.raises(OSError) as exc:
                server.start()
            assert exc.value.errno == errno.EADDRINUSE
        finally:
            server.stop()


@pytest.fixture
def discovered_server(monkeypatch: pytest.MonkeyPatch) -> MagicMock:
    monkeypatch.setattr(app, "state", State())
    app.state.starting_tools = set()
    app.state.cap_acquire_timeout = 0.0
    app.state.cap_registry = MagicMock(spec=CapabilityRegistry)
    app.state.cap_registry.acquire.return_value = None
    server = MagicMock()
    server.rpc.call_sync.return_value = ("ok", lambda: None)

    def module(name: str, *skills: SkillInfo) -> MagicMock:
        proxy = MagicMock(instance_name=name, remote_name=f"runs/test/modules/{name}")
        proxy.get_skills.return_value = list(skills)
        return proxy

    capture = SkillInfo("Camera", "capture", "{}", uses=("imaging",), lifecycle="background")
    clock = SkillInfo("Clock", "now", "{}")
    modules = [
        module("left", capture),
        module("right", capture),
        module("Logger"),
        module("Clock", clock),
    ]
    McpServer.on_system_modules(server, modules)
    return server


def test_discovery_lists_deployed_instances_and_empty_modules(
    discovered_server: MagicMock, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        "dimos.core.run_registry.get_most_recent", lambda domain_id: MagicMock(pid=7)
    )
    expected = {"left": ["capture"], "right": ["capture"], "Logger": [], "Clock": ["now"]}
    assert json.loads(McpServer.list_modules(discovered_server))["modules"] == expected
    assert json.loads(McpServer.server_status(discovered_server))["modules"] == list(expected)
    response = asyncio.run(
        handle_request({"method": "tools/list", "id": 1}, app.state.skills, app.state.rpc_calls)
    )
    assert response is not None
    assert [tool["name"] for tool in response["result"]["tools"]] == ["now"]


def test_ambiguous_skill_refused_before_acquire_or_dispatch(discovered_server: MagicMock) -> None:
    def call(name: str) -> dict[str, Any]:
        request = {"method": "tools/call", "id": 1, "params": {"name": name}}
        response = asyncio.run(handle_request(request, app.state.skills, app.state.rpc_calls))
        assert response is not None
        return response

    # The holder lookup still needs the lifecycle even when the bare name is ambiguous.
    assert app.state.skills_by_name["capture"].lifecycle == "background"
    result = call("capture")["result"]
    discovered_server.rpc.call_sync.assert_not_called()
    app.state.cap_registry.acquire.assert_not_called()
    assert result["isError"] is True
    text = result["content"][0]["text"]
    assert "ambiguous" in text.lower() and "left" in text and "right" in text

    assert call("now")["result"]["content"] == [{"type": "text", "text": "ok"}]
    discovered_server.rpc.call_sync.assert_called_once_with(
        "runs/test/modules/Clock/now", ((), {"_mcp_context": {"meta": {}}}), rpc_timeout=None
    )


def test_mcp_module_request_flow() -> None:
    schema = json.dumps(
        {
            "type": "object",
            "description": "Add two numbers",
            "properties": {"x": {"type": "integer"}, "y": {"type": "integer"}},
            "required": ["x", "y"],
        }
    )
    skills = [SkillInfo(class_name="TestSkills", func_name="add", args_schema=schema)]
    rpc_calls = _make_rpc_calls(skills, {"add": 5})

    response = asyncio.run(handle_request({"method": "tools/list", "id": 1}, skills, rpc_calls))
    assert response is not None
    assert response["result"]["tools"][0]["name"] == "add"
    assert response["result"]["tools"][0]["description"] == "Add two numbers"

    response = asyncio.run(
        handle_request(
            {
                "method": "tools/call",
                "id": 2,
                "params": {"name": "add", "arguments": {"x": 2, "y": 3}},
            },
            skills,
            rpc_calls,
        )
    )
    assert response is not None
    assert response["result"]["content"][0]["text"] == "5"
    rpc_calls["add"].assert_called_once_with(x=2, y=3, _mcp_context={"meta": {}})


def test_mcp_module_injects_progress_token_as_mcp_context() -> None:
    """When the client sends `_meta.progressToken`, the RPC call receives it as
    an `_mcp_context` kwarg so the `@skill` wrapper can stash it in the
    thread-local that `ToolStream` reads on construction."""
    schema = json.dumps({"type": "object", "properties": {"x": {"type": "integer"}}})
    skills = [SkillInfo(class_name="TestSkills", func_name="echo", args_schema=schema)]
    rpc_calls = _make_rpc_calls(skills, {"echo": "ok"})

    asyncio.run(
        handle_request(
            {
                "method": "tools/call",
                "id": 7,
                "params": {
                    "name": "echo",
                    "arguments": {"x": 42},
                    "_meta": {"progressToken": "pt-srv-test"},
                },
            },
            skills,
            rpc_calls,
        )
    )

    rpc_calls["echo"].assert_called_once_with(
        x=42,
        _mcp_context={"meta": {"progressToken": "pt-srv-test"}, "progress_token": "pt-srv-test"},
    )


def test_mcp_module_without_meta_passes_empty_meta() -> None:
    schema = json.dumps({"type": "object", "properties": {}})
    skills = [SkillInfo(class_name="TestSkills", func_name="ping", args_schema=schema)]
    rpc_calls = _make_rpc_calls(skills, {"ping": "pong"})

    asyncio.run(
        handle_request(
            {
                "method": "tools/call",
                "id": 8,
                "params": {"name": "ping", "arguments": {}},
            },
            skills,
            rpc_calls,
        )
    )

    rpc_calls["ping"].assert_called_once_with(_mcp_context={"meta": {}})


def test_mcp_module_handles_errors() -> None:
    schema = json.dumps({"type": "object", "properties": {}})
    skills = [
        SkillInfo(class_name="TestSkills", func_name="ok_skill", args_schema=schema),
        SkillInfo(class_name="TestSkills", func_name="fail_skill", args_schema=schema),
    ]

    rpc_calls = _make_rpc_calls(skills, {"ok_skill": "done"})
    rpc_calls["fail_skill"] = MagicMock(side_effect=RuntimeError("boom"))

    # All skills listed
    response = asyncio.run(handle_request({"method": "tools/list", "id": 1}, skills, rpc_calls))
    assert response is not None
    tool_names = {tool["name"] for tool in response["result"]["tools"]}
    assert "ok_skill" in tool_names
    assert "fail_skill" in tool_names

    # A raised skill error is a failed tool call carrying the exception text.
    response = asyncio.run(
        handle_request(
            {"method": "tools/call", "id": 2, "params": {"name": "fail_skill", "arguments": {}}},
            skills,
            rpc_calls,
        )
    )
    assert response is not None
    assert response["result"]["isError"] is True
    text = response["result"]["content"][0]["text"]
    assert "Error running tool 'fail_skill'" in text
    assert "RuntimeError: boom" in text

    # A skill that returns is not flagged.
    response = asyncio.run(
        handle_request(
            {"method": "tools/call", "id": 4, "params": {"name": "ok_skill", "arguments": {}}},
            skills,
            rpc_calls,
        )
    )
    assert response is not None
    assert "isError" not in response["result"]
    assert response["result"]["content"][0]["text"] == "done"

    # Unknown skill returns not found
    response = asyncio.run(
        handle_request(
            {"method": "tools/call", "id": 3, "params": {"name": "no_such", "arguments": {}}},
            skills,
            rpc_calls,
        )
    )
    assert response is not None
    assert response["result"]["isError"] is True
    assert "not found" in response["result"]["content"][0]["text"].lower()


def test_skill_result_without_strict_json_answers_with_text_only() -> None:
    """Strict JSON has no Infinity, so the endpoint could not render it as structuredContent."""
    schema = json.dumps({"type": "object", "properties": {}})
    skills = [SkillInfo(class_name="TestSkills", func_name="measure", args_schema=schema)]

    def measure(**_: object) -> SkillResult:
        return SkillResult("distance inf", metadata={"distance": float("inf")})

    response = asyncio.run(
        handle_request(
            {"method": "tools/call", "id": 5, "params": {"name": "measure", "arguments": {}}},
            skills,
            {"measure": measure},
        )
    )
    assert response is not None
    assert response["result"] == {
        "content": [
            {
                "type": "text",
                "text": '{"message": "distance inf", "duration_ms": 0.0, "metadata": {"distance": Infinity}}',
            }
        ]
    }


def test_mcp_module_initialize_and_unknown() -> None:
    response = asyncio.run(handle_request({"method": "initialize", "id": 1}, [], {}))
    assert response is not None
    assert response["result"]["serverInfo"]["name"] == "dimensional"

    response = asyncio.run(handle_request({"method": "unknown/method", "id": 2}, [], {}))
    assert response is not None
    assert response["error"]["code"] == -32601


def test_mcp_module_injects_acquire_token_for_capability_skill() -> None:
    """A capability-using skill receives a per-invocation `acquire_token` in its
    `_mcp_context`, and the registry records the hold under the tool name. The
    token lets the skill's stop frame release exactly this invocation's hold."""
    schema = json.dumps({"type": "object", "properties": {}})
    mover = SkillInfo(
        class_name="TestSkills",
        func_name="mover",
        args_schema=schema,
        uses=("movement",),
        lifecycle="background",
    )
    rpc_calls = _make_rpc_calls([mover], {"mover": "moving"})

    # `_handle_tools_call` reads skill metadata and the registry off `app.state`,
    # not the `skills` arg; set/restore them so other tests aren't affected.
    saved_skills = app.state.skills_by_name
    saved_registry = app.state.cap_registry
    app.state.skills_by_name = {"mover": mover}
    app.state.cap_registry = CapabilityRegistry()
    try:
        asyncio.run(
            handle_request(
                {"method": "tools/call", "id": 9, "params": {"name": "mover", "arguments": {}}},
                [mover],
                rpc_calls,
            )
        )
        ctx = rpc_calls["mover"].call_args.kwargs["_mcp_context"]
        assert isinstance(ctx["acquire_token"], str) and ctx["acquire_token"]
        # A background skill hands its hold off to the tool-stream lifecycle, so
        # the hold persists after the call, keyed by the tool name.
        assert app.state.cap_registry.snapshot() == {"movement": "mover"}
    finally:
        app.state.skills_by_name = saved_skills
        app.state.cap_registry = saved_registry


async def test_overlapping_starts_cannot_reverse_the_background_hold(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    follow = SkillInfo("Follower", "follow_person", "{}", ("movement",), "background")
    registry = CapabilityRegistry()
    monkeypatch.setattr(app.state, "skills_by_name", {follow.func_name: follow})
    monkeypatch.setattr(app.state, "cap_registry", registry)
    entered, resume = threading.Event(), threading.Event()
    tokens: list[str] = []

    def start(_mcp_context: dict[str, Any]) -> str:
        tokens.append(_mcp_context["acquire_token"])
        if len(tokens) == 1:
            entered.set()
            assert resume.wait(timeout=10)
        return "started"

    async def call(req_id: int) -> dict[str, Any]:
        response = await handle_request(
            {"id": req_id, "method": "tools/call", "params": {"name": follow.func_name}},
            [follow],
            {follow.func_name: start},
        )
        assert response is not None
        return response["result"]

    first = asyncio.create_task(call(1))
    try:
        assert await asyncio.to_thread(entered.wait, 5)
        second = await call(2)
    finally:
        resume.set()
        await first
    assert second.get("isError")
    assert len(tokens) == 1
    # A normal takeover after startup still works. Only the new stream can release it.
    assert not (await call(3)).get("isError")
    assert registry.release_by_token(tokens[0]) == []
    assert registry.release_by_token(tokens[1]) == ["movement"]
    assert registry.acquire(["movement"], "navigate_with_text", "next") is None


def test_refusal_message_distinguishes_holder_lifecycle() -> None:
    """The conflict message tells the LLM to call a stop tool for a background
    holder, but to wait for an instant holder (which has no stop tool)."""
    schema = json.dumps({"type": "object", "properties": {}})
    requester = SkillInfo(
        class_name="TestSkills",
        func_name="follow_person",
        args_schema=schema,
        uses=("movement",),
        lifecycle="background",
    )

    def _refusal_text(holder: SkillInfo) -> str:
        rpc_calls = _make_rpc_calls([requester], {"follow_person": "ok"})
        saved_skills = app.state.skills_by_name
        saved_registry = app.state.cap_registry
        saved_timeout = app.state.cap_acquire_timeout
        app.state.skills_by_name = {holder.func_name: holder, "follow_person": requester}
        registry = CapabilityRegistry()
        registry.acquire(["movement"], tool_name=holder.func_name, token="held")
        app.state.cap_registry = registry
        # An instant holder is waited on; keep that wait short so the test that
        # exercises the timeout path stays fast.
        app.state.cap_acquire_timeout = 0.05
        try:
            response = asyncio.run(
                handle_request(
                    {
                        "method": "tools/call",
                        "id": 1,
                        "params": {"name": "follow_person", "arguments": {}},
                    },
                    [requester],
                    rpc_calls,
                )
            )
            # The requester is refused, so its RPC never runs.
            rpc_calls["follow_person"].assert_not_called()
            assert response is not None
            assert response["result"]["isError"] is True
            return response["result"]["content"][0]["text"]
        finally:
            app.state.skills_by_name = saved_skills
            app.state.cap_registry = saved_registry
            app.state.cap_acquire_timeout = saved_timeout

    background_text = _refusal_text(
        SkillInfo(
            class_name="TestSkills",
            func_name="start_patrol",
            args_schema=schema,
            uses=("movement",),
            lifecycle="background",
        )
    )
    assert "held by 'start_patrol'" in background_text
    assert "stop tool" in background_text

    instant_text = _refusal_text(
        SkillInfo(
            class_name="TestSkills",
            func_name="turn_in_place",
            args_schema=schema,
            uses=("movement",),
            lifecycle="instant",
        )
    )
    assert "held by 'turn_in_place'" in instant_text
    assert "wait" in instant_text.lower()
    assert "stop tool" not in instant_text


def test_instant_holder_conflict_waits_then_runs() -> None:
    """A call blocked by an *instant* holder waits for the hold to clear and then
    runs, instead of being refused. This is what lets two same-capability instant
    tools requested 'at the same time' both succeed (serialized)."""
    schema = json.dumps({"type": "object", "properties": {}})
    holder = SkillInfo(
        class_name="TestSkills",
        func_name="weigh_payload",
        args_schema=schema,
        uses=("payload",),
        lifecycle="instant",
    )
    requester = SkillInfo(
        class_name="TestSkills",
        func_name="secure_payload",
        args_schema=schema,
        uses=("payload",),
        lifecycle="instant",
    )
    rpc_calls = _make_rpc_calls([requester], {"secure_payload": "secured"})

    saved_skills = app.state.skills_by_name
    saved_registry = app.state.cap_registry
    saved_timeout = app.state.cap_acquire_timeout
    app.state.skills_by_name = {"weigh_payload": holder, "secure_payload": requester}
    registry = CapabilityRegistry()
    registry.acquire(["payload"], tool_name="weigh_payload", token="held")
    app.state.cap_registry = registry
    app.state.cap_acquire_timeout = 2.0
    # Free the holder shortly after the requester starts waiting on it.
    releaser = threading.Timer(0.1, registry.release_by_token, args=("held",))
    releaser.start()
    try:
        response = asyncio.run(
            handle_request(
                {
                    "method": "tools/call",
                    "id": 1,
                    "params": {"name": "secure_payload", "arguments": {}},
                },
                [requester],
                rpc_calls,
            )
        )
        # It waited for the hold to clear, then actually ran the tool.
        assert response is not None
        assert response["result"]["content"][0]["text"] == "secured"
        rpc_calls["secure_payload"].assert_called_once()
    finally:
        releaser.join()
        app.state.skills_by_name = saved_skills
        app.state.cap_registry = saved_registry
        app.state.cap_acquire_timeout = saved_timeout
