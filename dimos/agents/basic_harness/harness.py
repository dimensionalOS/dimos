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

"""Thin OpenAI Responses-API agent loop (basic agent harness).

Not DimOS Agent / LangGraph. Uses the official ``openai`` SDK so
``opentelemetry-instrumentation-genai-openai`` can emit GenAI LLM spans.
Agent invoke + tool execute spans are created here on top of that.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Callable

from openai import OpenAI

from dimos.agents.basic_harness.otel import (
    flush_otel,
    get_tracer,
    otel_status_error,
    otel_trace_dir,
    setup_otel,
    span_attrs_tool,
)

OnTool = Callable[[str, dict[str, Any]], Any]


@dataclass
class ToolResult:
    """Return this from ``on_tool`` when the tool also injects follow-up input items.

    ``output`` is JSON-serialized into ``function_call_output``. ``followup`` is
    appended as extra Responses ``input`` items (e.g. a user turn with images).
    """

    output: Any
    followup: list[dict[str, Any]] | None = None


@dataclass
class LlmRound:
    round: int
    response_id: str | None
    output_types: list[str]
    function_calls: list[str]


@dataclass
class ToolCall:
    round: int
    name: str
    args: dict[str, Any]
    result: Any
    call_id: str


@dataclass
class AgentTrace:
    llm_rounds: list[LlmRound] = field(default_factory=list)
    tool_calls: list[ToolCall] = field(default_factory=list)

    def as_tool_list(self) -> list[dict[str, Any]]:
        """Compact tool-only list (compatible with older EQA ``trace`` field)."""
        return [dict(tool=t.name, args=t.args, result=t.result) for t in self.tool_calls]

    def as_dict(self) -> dict[str, Any]:
        return dict(
            llm_rounds=[
                dict(round=r.round, response_id=r.response_id, output_types=r.output_types,
                     function_calls=r.function_calls)
                for r in self.llm_rounds
            ],
            tool_calls=[
                dict(round=t.round, name=t.name, args=t.args, result=t.result, call_id=t.call_id)
                for t in self.tool_calls
            ],
        )


def text_of(response: Any) -> str:
    """Concatenate ``output_text`` chunks from a Responses API result."""
    chunks: list[str] = []
    for item in response.output:
        if getattr(item, "type", None) != "message":
            continue
        for part in item.content:
            if getattr(part, "type", None) == "output_text":
                chunks.append(part.text)
    return "".join(chunks).strip()


def _as_tool_result(value: Any) -> ToolResult:
    return value if isinstance(value, ToolResult) else ToolResult(output=value)


def _dump(value: Any) -> str:
    return value if isinstance(value, str) else json.dumps(value)


def _output_item_dict(item: Any) -> dict[str, Any]:
    """Convert a Responses output item into a dict safe to re-send as input."""
    if hasattr(item, "model_dump"):
        data = item.model_dump(exclude_none=True)
    elif isinstance(item, dict):
        data = dict(item)
    else:
        raise TypeError(f"unsupported output item: {type(item)!r}")
    return data


class BasicAgentHarness:
    """Minimal tool-using agent on top of ``client.responses.create``."""

    def __init__(
        self,
        client: OpenAI | None = None,
        *,
        model: str,
        api_key: str | None = None,
        max_rounds: int = 10,
        agent_name: str = "basic_agent",
    ) -> None:
        setup_otel()
        self.client = client or OpenAI(api_key=api_key)
        self.model = model
        self.max_rounds = max_rounds
        self.agent_name = agent_name
        self._tracer = get_tracer()

    def complete(
        self,
        input: Any,
        *,
        case_id: str | None = None,
        **kwargs: Any,
    ) -> tuple[str, AgentTrace]:
        """Single LLM call, no tools. Returns (text, trace with one llm round)."""
        attrs = {
            "gen_ai.operation.name": "invoke_agent",
            "gen_ai.provider.name": "openai",
            "gen_ai.request.model": self.model,
            "gen_ai.agent.name": self.agent_name,
            "harness.mode": "complete",
        }
        if case_id:
            attrs["eqa.case_id"] = case_id
        with self._tracer.start_as_current_span(f"invoke_agent {self.agent_name}", attributes=attrs):
            response = self.client.responses.create(model=self.model, input=input, **kwargs)
            trace_out = AgentTrace()
            trace_out.llm_rounds.append(
                LlmRound(
                    round=0,
                    response_id=getattr(response, "id", None),
                    output_types=[getattr(o, "type", "?") for o in response.output],
                    function_calls=[],
                )
            )
            return text_of(response), trace_out

    def run(
        self,
        *,
        input: list[dict[str, Any]],
        tools: list[dict[str, Any]] | None = None,
        on_tool: OnTool | None = None,
        force_answer: str = "Answer now in a few words.",
        case_id: str | None = None,
        **kwargs: Any,
    ) -> tuple[str, AgentTrace]:
        """Run the tool loop until the model stops calling tools or ``max_rounds`` hits."""
        if tools and on_tool is None:
            raise ValueError("on_tool is required when tools are provided")

        items: list[dict[str, Any]] = list(input)
        agent_trace = AgentTrace()
        tool_defs = tools or None
        attrs = {
            "gen_ai.operation.name": "invoke_agent",
            "gen_ai.provider.name": "openai",
            "gen_ai.request.model": self.model,
            "gen_ai.agent.name": self.agent_name,
            "harness.mode": "tool_loop",
            "harness.max_rounds": self.max_rounds,
        }
        if case_id:
            attrs["eqa.case_id"] = case_id

        with self._tracer.start_as_current_span(f"invoke_agent {self.agent_name}", attributes=attrs) as root:
            for round_i in range(self.max_rounds):
                create_kwargs: dict[str, Any] = dict(model=self.model, input=items, **kwargs)
                if tool_defs is not None:
                    create_kwargs["tools"] = tool_defs
                response = self.client.responses.create(**create_kwargs)

                calls = [o for o in response.output if getattr(o, "type", None) == "function_call"]
                keep = [
                    o for o in response.output
                    if getattr(o, "type", None) in ("function_call", "reasoning")
                ]
                items += [_output_item_dict(o) for o in keep]

                agent_trace.llm_rounds.append(
                    LlmRound(
                        round=round_i,
                        response_id=getattr(response, "id", None),
                        output_types=[getattr(o, "type", "?") for o in response.output],
                        function_calls=[getattr(c, "name", "") for c in calls],
                    )
                )

                if not calls:
                    root.set_attribute("harness.llm_rounds", len(agent_trace.llm_rounds))
                    root.set_attribute("harness.tool_calls", len(agent_trace.tool_calls))
                    return text_of(response), agent_trace

                assert on_tool is not None
                for call in calls:
                    args = json.loads(call.arguments or "{}")
                    with self._tracer.start_as_current_span(
                        f"execute_tool {call.name}",
                        attributes=span_attrs_tool(call.name, args),
                    ) as tool_span:
                        try:
                            packed = _as_tool_result(on_tool(call.name, args))
                        except Exception as error:  # noqa: BLE001 — surface tool errors to the model
                            tool_span.record_exception(error)
                            status = otel_status_error(str(error))
                            if status is not None:
                                tool_span.set_status(status)
                            packed = ToolResult(output=dict(error=f"{type(error).__name__}: {error}"))
                        else:
                            tool_span.set_attribute(
                                "gen_ai.tool.call.result",
                                _dump(packed.output)[:8000],
                            )
                    agent_trace.tool_calls.append(
                        ToolCall(
                            round=round_i,
                            name=call.name,
                            args=args,
                            result=packed.output,
                            call_id=call.call_id,
                        )
                    )
                    items.append(
                        dict(
                            type="function_call_output",
                            call_id=call.call_id,
                            output=_dump(packed.output),
                        )
                    )
                    if packed.followup:
                        items.extend(packed.followup)

            items.append(dict(role="user", content=force_answer))
            # Nested complete would open another invoke_agent span; call the SDK directly.
            response = self.client.responses.create(model=self.model, input=items, **kwargs)
            text = text_of(response)
            agent_trace.llm_rounds.append(
                LlmRound(
                    round=self.max_rounds,
                    response_id=getattr(response, "id", None),
                    output_types=[getattr(o, "type", "?") for o in response.output],
                    function_calls=[],
                )
            )
            root.set_attribute("harness.llm_rounds", len(agent_trace.llm_rounds))
            root.set_attribute("harness.tool_calls", len(agent_trace.tool_calls))
            root.set_attribute("harness.forced_answer", True)
            return text, agent_trace


__all__ = [
    "AgentTrace",
    "BasicAgentHarness",
    "LlmRound",
    "ToolCall",
    "ToolResult",
    "flush_otel",
    "get_tracer",
    "otel_trace_dir",
    "setup_otel",
    "text_of",
]
