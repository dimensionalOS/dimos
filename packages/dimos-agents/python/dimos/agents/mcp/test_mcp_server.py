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
from collections.abc import Iterator
import errno
import json
import socket
import threading
from typing import Any
from unittest.mock import MagicMock

import pytest
import requests

from dimos.agents.capabilities import CapabilityRegistry
from dimos.agents.mcp.mcp_server import McpServer, app, handle_request
from dimos.agents.skill_result import SkillResult
from dimos.core.global_config import GlobalConfig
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
def running_server(unused_tcp_port: int) -> Iterator[str]:
    """The URL of a server that answers on a free port."""
    allowed = GlobalConfig(allowed_pages="https://ops.example")
    server = McpServer(host="127.0.0.1", port=unused_tcp_port, g=allowed)
    try:
        server.start()
        yield server.mcp_url()
    finally:
        server.stop()
        app.state.allowed_pages = ""


@pytest.mark.parametrize(
    ("origin", "host", "status"),
    [
        # Coding agents and `dimos mcp`, also through a tunnel with a name of its own
        (None, "localhost:9990", 200),
        (None, "words-of-a-tunnel.example", 200),
        # The MCP Inspector
        ("http://localhost:6274", "localhost:9990", 200),
        ("http://robot.local:6274", "robot.local:9990", 200),
        ("https://ops.example", "localhost:9990", 200),
        ("https://site.example", "localhost:9990", 403),
        ("http://site.example:9990", "site.example:9990", 403),
        ("null", "localhost:9990", 403),
    ],
)
def test_only_programs_and_own_pages_may_call(
    running_server: str, origin: str | None, host: str, status: int
) -> None:
    # A page can send this type without the browser asking the server first.
    headers = {"Host": host, "Content-Type": "text/plain"}
    if origin is not None:
        headers["Origin"] = origin
    request = json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize"})

    with requests.Session() as session:
        session.trust_env = False  # No proxy between the test and the server.
        called = session.post(running_server, data=request, headers=headers, timeout=10)
        with session.get(running_server, headers=headers, timeout=10, stream=True) as events:
            listened = events.status_code

    assert (called.status_code, listened) == (status, status)
    assert ("result" in called.json()) == (status == 200)
    if origin is not None and status == 200:  # Else the browser hides the answer from the page.
        assert called.headers["Access-Control-Allow-Origin"] in ("*", origin)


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
