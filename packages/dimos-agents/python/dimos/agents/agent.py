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

from collections.abc import Callable, Iterator
from concurrent.futures import Future, wait
import os
from pathlib import Path
from queue import Empty, Queue
from threading import Event, RLock, Thread
import time
from typing import Any
import uuid
import warnings

from langchain_core._api.deprecation import LangChainPendingDeprecationWarning

# Importing langchain_core un-mutes its pending-deprecation warnings, so this ignore
# must be registered after that import to take precedence. It silences the noisy
# `allowed_objects` warning emitted when langchain.agents pulls in langgraph.checkpoint.
warnings.filterwarnings("ignore", category=LangChainPendingDeprecationWarning)

from langchain_core.messages import AIMessage, HumanMessage, ToolMessage
from langchain_core.messages.base import BaseMessage
from langchain_core.tools import StructuredTool, ToolException
from langgraph.graph.state import CompiledStateGraph
from reactivex.disposable import Disposable
import requests

from dimos.agents.base_agent import BaseAgent
from dimos.agents.llm_trace import tracing_http_client
from dimos.agents.mcp import tool_stream
from dimos.agents.mcp.constants import TOOL_ORIGIN_KEY, TURN_FAILED_KEY
from dimos.agents.mcp.mcp_adapter import McpError, checked_tool_content, tool_content_text
from dimos.agents.mcp.spec import McpServerSpec
from dimos.agents.system_prompt import SYSTEM_PROMPT
from dimos.agents.utils import check_chat_model_provider, pretty_print_langchain_message
from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import ModuleConfig
from dimos.core.module_events import ModuleEvent
from dimos.core.rpc_client import RPCClient
from dimos.utils.logging_config import setup_logger
from dimos.utils.optional_dependencies import check_imports
from dimos.utils.sequential_ids import SequentialIds

logger = setup_logger()

_RESPONSES_REASONING_MODEL_PREFIXES = ("gpt-5", "o1", "o3", "o4")
# How much of a failed turn's error message goes into the agent's history.
_FAILED_TURN_ERROR_CHARS = 300
# How long a turn waits for the agent to have the tools of its MCP server.
_TOOLS_TIMEOUT_S = 10.0


def _preload_agent_deps() -> None:
    import langchain.agents
    import langchain.chat_models  # noqa: F401
    import langchain_openai  # noqa: F401


def _uses_responses_api(model_name: str) -> bool:
    return ":" not in model_name and model_name.startswith(_RESPONSES_REASONING_MODEL_PREFIXES)


def init_model(model_name: str, trace_dir: Path | None = None) -> Any:
    """Initialize a model while preserving LangChain provider resolution.

    With *trace_dir*, every request/response body goes to disk whole
    (:mod:`dimos.agents.llm_trace`). Only OpenAI-backed models take the
    ``http_client``; other providers keep working, untraced at the wire.
    """
    # ~2s: langchain's chat-model machinery pulls transformers+torch; deferred to
    # keep module import (test collection, CLI startup) light.
    from langchain.chat_models import init_chat_model
    from langchain_openai import ChatOpenAI

    client = None if trace_dir is None else tracing_http_client(trace_dir)
    if not _uses_responses_api(model_name):
        model = init_chat_model(model=model_name)
        if client is not None and isinstance(model, ChatOpenAI):
            return init_chat_model(model=model_name, http_client=client)
        return model

    return ChatOpenAI(
        model=model_name,
        use_responses_api=True,
        reasoning={"effort": "medium", "summary": "auto"},
        http_client=client,
    )


class AgentConfig(ModuleConfig):
    system_prompt: str | None = SYSTEM_PROMPT
    model: str = "gpt-5.6-luna"
    model_fixture: str | None = None
    # None: the McpServer in this blueprint; without one the agent has no tools.
    mcp_server_url: str | None = None
    trace_dir: Path | None = None


class Agent(BaseAgent[HumanMessage, AIMessage]):
    required_imports = ("langchain",)
    config: AgentConfig

    # Ready each time it has the tools of its MCP server.
    ready_when_started = False

    # Injected when the blueprint has an McpServer.
    _mcp_server: McpServerSpec | None = None

    _lock: RLock
    _state_graph: CompiledStateGraph[Any, Any, Any, Any] | None
    _message_queue: Queue[BaseMessage]
    _agent_tools: list[StructuredTool] | None
    _tool_registry: dict[str, dict[str, Any]]
    _history: list[BaseMessage]
    _thread: Thread
    _stop_event: Event
    _artifacts: list[BaseMessage]
    _http_client: requests.Session
    _seq_ids: SequentialIds
    _tool_stream_cleanup: Callable[[], None] | None

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        super().check_dependencies(**kwargs)
        if kwargs.get("model_fixture") is not None:
            # MockModel only needs its default OpenAI provider when recording.
            if os.getenv("RECORD"):
                check_imports(cls, "langchain_openai")
            return

        # init_model imports ChatOpenAI even for models resolved by LangChain.
        check_imports(cls, "langchain_openai")
        model = kwargs.get("model", AgentConfig.model_fields["model"].default)
        if not _uses_responses_api(model):
            check_chat_model_provider(model)

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = RLock()
        self._state_graph = None
        self._message_queue = Queue()
        self._agent_tools = None
        self._tool_registry = {}
        self._history = []
        self._thread = Thread(
            target=self._thread_loop,
            name=f"{self.__class__.__name__}-thread",
            daemon=True,
        )
        self._stop_event = Event()
        # Set once the agent has the tools of its MCP server. A turn waits for it.
        self._tools_bound = Event()
        self._artifacts = []  # images the tools of the turn in progress returned
        self._http_client = requests.Session()
        # Reduce errors caused by POST requests failing as the server closes
        # a keep-alive connection by never reusing the connection.
        self._http_client.headers["Connection"] = "close"
        self._seq_ids = SequentialIds()
        self._tool_stream_cleanup = None
        self._mcp_url: str | None = None
        if self.config.model_fixture is None:
            Thread(target=_preload_agent_deps, name="Agent-preload", daemon=True).start()

    def _server_url(self) -> str | None:
        """The MCP endpoint: configured, else the blueprint's McpServer, else none."""
        if self._mcp_url is None:
            if self.config.mcp_server_url is not None:
                self._mcp_url = self.config.mcp_server_url
            elif self._mcp_server is not None:
                self._mcp_url = str(self._mcp_server.mcp_url())
        return self._mcp_url

    def _mcp_request(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        body: dict[str, Any] = {
            "jsonrpc": "2.0",
            "id": self._seq_ids.next(),
            "method": method,
        }
        if params is not None:
            body["params"] = params

        url = self._server_url()
        if url is None:
            raise RuntimeError("Agent has no MCP server")
        resp = self._http_client.post(url, json=body, timeout=120.0)
        resp.raise_for_status()
        data = resp.json()

        if "error" in data:
            raise RuntimeError(f"MCP error {data['error']['code']}: {data['error']['message']}")

        result: dict[str, Any] = data.get("result")
        return result

    def _mcp_tool_call(self, name: str, arguments: dict[str, Any]) -> list[dict[str, Any]]:
        progress_token = str(uuid.uuid4())
        result = self._mcp_request(
            "tools/call",
            {
                "name": name,
                "arguments": arguments,
                "_meta": {"progressToken": progress_token},
            },
        )
        return checked_tool_content(name, result)

    def _on_tool_stream_message(self, msg: dict[str, Any]) -> None:
        method = msg.get("method")
        params = msg.get("params") or {}
        if method == tool_stream.NOTIFICATIONS_PROGRESS_METHOD:
            text = params.get("message") or ""
            tool_name = (params.get("_meta") or {}).get("tool_name") or "tool"
        elif method == tool_stream.NOTIFICATIONS_MESSAGE_METHOD:
            text = params.get("data") or ""
            tool_name = params.get("logger") or "tool"
        else:
            return
        if not text:
            return
        self._message_queue.put(HumanMessage(content=f"[tool:{tool_name}] {text}"))

    def _fetch_tools(self, timeout: float = 60.0, interval: float = 1.0) -> list[StructuredTool]:
        result = self._try_fetch_tools(timeout=timeout, interval=interval)
        if self._stop_event.is_set():
            return []
        if result is None:
            raise RuntimeError(f"Failed to fetch tools from MCP server {self._server_url()}")

        raw_tools = result.get("tools", [])
        self._tool_registry = {t["name"]: t for t in raw_tools}
        tools = [self._mcp_tool_to_langchain(t) for t in raw_tools]

        if not tools:
            logger.warning("No tools found from MCP server.")
        else:
            tool_names = [t.name for t in tools]
            logger.info("Discovered tools from MCP server.", tools=tool_names, n_tools=len(tools))

        return tools

    def _try_fetch_tools(self, timeout: float, interval: float) -> dict[str, Any] | None:
        # A remote tools/list can be slow. Let stop release the startup RPC
        # while the outstanding HTTP request finishes on its own thread.
        pending: Future[dict[str, Any] | None] = Future()

        def discover() -> None:
            try:
                pending.set_result(self._discover_tools(timeout, interval))
            except BaseException as error:
                pending.set_exception(error)

        Thread(target=discover, name="Agent-discovery", daemon=True).start()
        while not self._stop_event.is_set():
            if wait([pending], timeout=0.1).done:
                return pending.result()
        return None

    def _discover_tools(self, timeout: float, interval: float) -> dict[str, Any] | None:
        deadline = time.monotonic() + timeout
        while not self._stop_event.is_set():
            try:
                self._mcp_request("initialize")
                if self._stop_event.is_set():
                    return None
                return self._mcp_request("tools/list")
            except (requests.ConnectionError, requests.Timeout):
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self._stop_event.wait(min(interval, remaining)):
                    break
        return None

    def _mcp_tool_to_langchain(self, mcp_tool: dict[str, Any]) -> StructuredTool:
        name = mcp_tool["name"]
        description = mcp_tool.get("description", "")
        input_schema = mcp_tool.get("inputSchema", {"type": "object", "properties": {}})

        def call_tool(**kwargs: Any) -> str:
            try:
                content = self._mcp_tool_call(name, kwargs)
            except McpError as exc:
                raise ToolException(str(exc)) from exc
            text = tool_content_text(content)

            # Images need to be added to the history separately because they
            # cannot be included in the tool response for OpenAI models and
            # probably others.
            for item in content:
                if item.get("type") != "text":
                    uuid_ = str(uuid.uuid4())
                    text += f"Tool call started with UUID: {uuid_}. You will be updated with the result soon."
                    _append_image_to_history(self, name, uuid_, _image_block_for_model(item))

            return text

        return StructuredTool(
            name=name,
            description=description,
            func=call_tool,
            args_schema=input_schema,
            handle_tool_error=True,
        )

    @rpc
    def start(self) -> None:
        super().start()

        def _on_human_input(string: str) -> None:
            self._message_queue.put(HumanMessage(content=string))

        self.register_disposable(Disposable(self.human_input.subscribe(_on_human_input)))

        # Subscribe directly over LCM rather than through the server's GET
        # /mcp SSE channel.  HTTP would add a startup race: the first few
        # updates of a short-lived stream can fire before the SSE connection
        # is established.  External clients like Claude Code still use GET
        # /mcp, which the server fans out to from the same LCM topic.
        self._tool_stream_cleanup = tool_stream.subscribe(self._on_tool_stream_message)

        server = self._mcp_server
        address = server.remote_name if isinstance(server, RPCClient) else None
        if address is None or self.config.mcp_server_url is not None:
            # Nothing says when a configured server, or none, has its tools.
            self._refresh_tools()
        else:
            # A model that cannot be built fails the start here. The tools follow.
            self._rebuild_agent()
        if address is not None:
            # By its address, as the server may run under another coordinator.
            self.watch_modules(self._on_mcp_server_event, address)

    def _on_mcp_server_event(self, event: ModuleEvent) -> None:
        # McpServer says module_ready each time its tool list changed.
        if event.event == "module_ready":
            self._refresh_tools()

    def _refresh_tools(self) -> None:
        """Fetch the MCP server's tools and bind them, then start taking messages."""
        bound = self._tool_registry
        if self._server_url() is None:
            logger.info("No MCP server; the agent runs without tools.")
            self._agent_tools = []
        else:
            self._agent_tools = self._fetch_tools()
        if self._stop_event.is_set():
            return
        # The server says it is ready once for each module with skills. Building again
        # with the same tools would only start the model over.
        if self._state_graph is None or self._tool_registry != bound:
            self._rebuild_agent()
        with self._lock:
            if not self._stop_event.is_set() and not self._thread.is_alive():
                self._thread.start()
        self._tools_bound.set()
        self.announce_ready()

    def _rebuild_agent(self) -> None:
        # ~2s: pulls transformers+torch; deferred to keep module import light.
        from langchain.agents import create_agent

        # Under the lock, or a concurrent set_trace_dir can lose its path to this build.
        with self._lock:
            if self.config.model_fixture is not None:
                from dimos.agents.testing.mock_model import MockModel

                model = MockModel(json_path=self.config.model_fixture)
            else:
                model = init_model(self.config.model, trace_dir=self.config.trace_dir)
            logger.info(
                "Agent model ready.",
                model=self.config.model_fixture or self.config.model,
                backend=type(model).__name__,
                trace_dir=str(self.config.trace_dir) if self.config.trace_dir else None,
            )
            self._state_graph = create_agent(
                model=model,
                tools=self._agent_tools or [],
                system_prompt=self.config.system_prompt,
            )

    @rpc
    def stop(self) -> None:
        # Unsubscribe first so no new tool-stream messages can arrive while
        # the worker thread is draining and joining.
        if self._tool_stream_cleanup is not None:
            self._tool_stream_cleanup()
            self._tool_stream_cleanup = None
        self._stop_event.set()
        # Wakes a turn that waits for the tools.
        self._tools_bound.set()
        if self._thread.is_alive():
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        self._http_client.close()
        super().stop()

    @rpc
    def trace_dir(self) -> Path | None:
        """Where raw LLM request/response bodies go; ``None`` when tracing is off."""
        return self.config.trace_dir

    @rpc
    def set_trace_dir(self, path: str | None) -> None:
        """Point raw LLM capture at *path* and rebuild the model to pick it
        up; ``None`` turns tracing off."""
        with self._lock:
            self.config.trace_dir = Path(path) if path is not None else None
            if self._state_graph is not None:
                self._rebuild_agent()

    @rpc
    def add_message(self, message: BaseMessage) -> None:
        self._message_queue.put(message)

    @rpc
    def infer(self, x: HumanMessage) -> AIMessage:
        """Run one turn on x, under the lock the message loop takes, and return its answer."""
        # The tools come once the MCP server has listed the whole deployment, which
        # can be a moment after the blueprint has started.
        bound = self._state_graph is not None and self._tools_bound.wait(_TOOLS_TIMEOUT_S)
        with self._lock:
            if self._state_graph is None or not bound or self._stop_event.is_set():
                raise RuntimeError("Agent is not running; it starts with the blueprint")
            turn = self._process_message(self._state_graph, x)
            if self._stop_event.is_set():
                raise RuntimeError("Agent stopped before it answered")
        answers = [m for m in turn if isinstance(m, AIMessage)]
        failed = [m for m in answers if TURN_FAILED_KEY in m.additional_kwargs]
        if failed or not answers:
            raise RuntimeError(str(failed[0].text) if failed else "The turn produced no answer")
        return answers[-1]

    @rpc
    def dispatch_continuation(
        self, continuation: dict[str, Any], continuation_context: dict[str, Any]
    ) -> None:
        """Execute a tool continuation with detection data, bypassing the LLM.

        Called by trigger tools (e.g. look_out_for) to immediately invoke a
        follow-up tool when a detection fires, without waiting for the LLM to
        reason about the next action.

        Args:
            continuation: ``{"tool": "<name>", "args": {…}}`` — the tool to
                call and its arguments.  Argument values that are strings
                starting with ``$`` are treated as template variables and
                resolved against *continuation_context* (e.g. ``"$bbox"``).
            continuation_context: runtime detection data, e.g.
                ``{"bbox": [x1, y1, x2, y2], "label": "person"}``.
        """
        tool_name = continuation.get("tool")
        if not tool_name:
            self._message_queue.put(
                HumanMessage(f"Continuation failed: missing 'tool' key in {continuation}")
            )
            return

        if tool_name not in self._tool_registry:
            self._message_queue.put(
                HumanMessage(f"Continuation failed: tool '{tool_name}' not found")
            )
            return

        tool_args: dict[str, Any] = dict(continuation.get("args", {}))

        # Substitute $-prefixed template variables from continuation_context
        for key, value in tool_args.items():
            if isinstance(value, str) and value.startswith("$"):
                context_key = value[1:]
                if context_key in continuation_context:
                    tool_args[key] = continuation_context[context_key]

        try:
            text = tool_content_text(self._mcp_tool_call(tool_name, tool_args))
        except Exception as e:
            self._message_queue.put(
                HumanMessage(f"Continuation '{tool_name}' failed with error: {e}")
            )
            return

        label = continuation_context.get("label", "unknown")
        self._message_queue.put(
            HumanMessage(
                f"Automatically executed '{tool_name}' as a continuation of lookout "
                f"detection (detected: {label}). Result: {text or 'started'}"
            )
        )

    def _thread_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                message = self._message_queue.get(timeout=0.5)
            except Empty:
                continue

            with self._lock:
                if not self._state_graph:
                    raise ValueError("No state graph initialized")
                self._process_message(self._state_graph, message)

    def _process_message(
        self, state_graph: CompiledStateGraph[Any, Any, Any, Any], message: BaseMessage
    ) -> list[BaseMessage]:
        """Run one turn on message and return every message the turn added to the history."""
        self.agent_idle.publish(False)
        turn_start = len(self._history)
        self._call_model(state_graph, message)
        # The model sees an image a tool returned as the next message, before the turn ends.
        while self._artifacts and not self._stop_event.is_set():
            self._call_model(state_graph, self._artifacts.pop(0))
        self._artifacts.clear()  # images left unseen when the agent stopped mid-turn
        if self._message_queue.empty():
            self.agent_idle.publish(True)
        return self._history[turn_start:]

    def _call_model(
        self, state_graph: CompiledStateGraph[Any, Any, Any, Any], message: BaseMessage
    ) -> None:
        turn_start = len(self._history)
        self._record(message)

        try:
            for update in state_graph.stream({"messages": self._history}, stream_mode="updates"):
                for node_output in update.values():
                    for msg in node_output.get("messages", []):
                        self._record(msg)
        except Exception as e:
            # Letting this escape would end the thread, and no later message, tool
            # updates included, would be processed. Log it and return; the failed
            # message is not retried.
            logger.exception("Agent turn failed", error=f"{type(e).__name__}: {e}")
            failure = f"{type(e).__name__}: {str(e)[:_FAILED_TURN_ERROR_CHARS]}"
            # Model APIs reject a history with an unanswered tool call, so answer
            # each one with an error.
            for call_id in _unanswered_tool_calls(self._history[turn_start + 1 :]):
                self._record(
                    ToolMessage(
                        content=(
                            f"No result: the agent turn failed with {failure}. "
                            "The call may or may not have run."
                        ),
                        tool_call_id=call_id,
                        status="error",
                    )
                )
            self._record(
                AIMessage(
                    content=f"This turn failed with {failure}",
                    additional_kwargs={TURN_FAILED_KEY: True},
                )
            )

    def _record(self, message: BaseMessage) -> None:
        self._history.append(message)
        pretty_print_langchain_message(message)
        self.agent.publish(message)


def _unanswered_tool_calls(messages: list[BaseMessage]) -> Iterator[str]:
    answered = {m.tool_call_id for m in messages if isinstance(m, ToolMessage)}
    for message in messages:
        if not isinstance(message, AIMessage):
            continue
        for call in message.tool_calls:
            call_id = call["id"]
            if call_id is not None and call_id not in answered:
                yield call_id


def _image_block_for_model(item: Any) -> Any:
    """Turn a standard MCP image block into the image_url block models accept."""
    if not isinstance(item, dict) or item.get("type") != "image":
        return item
    data = item.get("data")
    mime = item.get("mimeType") or "image/jpeg"
    if not data:
        return item
    return {"type": "image_url", "image_url": {"url": f"data:{mime};base64,{data}"}}


def _append_image_to_history(agent: Agent, func_name: str, uuid_: str, result: Any) -> None:
    # Tagged with its tool, or chat UIs would show this user turn as typed input.
    agent._artifacts.append(
        HumanMessage(
            content=[
                {
                    "type": "text",
                    "text": f"This is the artefact for the '{func_name}' tool with UUID:={uuid_}.",
                },
                result,
            ],
            additional_kwargs={TOOL_ORIGIN_KEY: func_name},
        )
    )
