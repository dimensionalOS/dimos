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

"""OpenTelemetry setup for the basic agent harness (local JSONL + optional OTLP).

OTEL SDK / GenAI instrumentor are soft dependencies: when missing, tracers are
no-ops so importing the harness does not require installing OTEL extras.
"""

from __future__ import annotations

import json
import os
import threading
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator, Sequence

_LOCK = threading.Lock()
_STARTED = False
_PROVIDER: Any = None
_TRACE_DIR: Path | None = None
_OTEL_AVAILABLE = False

try:
    from opentelemetry import trace
    from opentelemetry.sdk.resources import Resource
    from opentelemetry.sdk.trace import ReadableSpan, TracerProvider
    from opentelemetry.sdk.trace.export import BatchSpanProcessor, SpanExporter, SpanExportResult
    from opentelemetry.trace import Status, StatusCode, Tracer

    _OTEL_AVAILABLE = True
except ImportError:  # pragma: no cover - optional
    trace = None  # type: ignore[assignment]
    Resource = None  # type: ignore[assignment,misc]
    ReadableSpan = Any  # type: ignore[misc,assignment]
    TracerProvider = None  # type: ignore[assignment,misc]
    BatchSpanProcessor = None  # type: ignore[assignment,misc]
    SpanExporter = object  # type: ignore[misc,assignment]
    SpanExportResult = None  # type: ignore[assignment]
    Status = None  # type: ignore[assignment]
    StatusCode = None  # type: ignore[assignment]
    Tracer = Any  # type: ignore[misc,assignment]


class _NullSpan:
    def set_attribute(self, *_args: Any, **_kwargs: Any) -> None:
        return None

    def record_exception(self, *_args: Any, **_kwargs: Any) -> None:
        return None

    def set_status(self, *_args: Any, **_kwargs: Any) -> None:
        return None

    def __enter__(self) -> _NullSpan:
        return self

    def __exit__(self, *_exc: Any) -> None:
        return None


class _NullTracer:
    def start_as_current_span(self, *_args: Any, **_kwargs: Any) -> _NullSpan:
        return _NullSpan()


class JsonlSpanExporter(SpanExporter):  # type: ignore[misc,valid-type]
    """Append each finished span as one JSON object per line under ``trace_dir``."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()

    def export(self, spans: Sequence[Any]) -> Any:
        lines = [json.dumps(json.loads(span.to_json()), ensure_ascii=False) for span in spans]
        payload = "\n".join(lines) + ("\n" if lines else "")
        with self._lock:
            with self.path.open("a", encoding="utf-8") as handle:
                handle.write(payload)
        return SpanExportResult.SUCCESS if SpanExportResult is not None else None

    def shutdown(self) -> None:
        return None


def setup_otel(
    *,
    service_name: str = "basic-agent-harness",
    trace_dir: Path | str | None = None,
    capture_content: bool = True,
) -> Path:
    """Idempotent: TracerProvider + optional OpenAI GenAI instrumentor + JSONL exporter.

    Returns the trace directory even when OTEL is not installed (no spans written).
    """
    global _STARTED, _PROVIDER, _TRACE_DIR
    with _LOCK:
        if _STARTED and _TRACE_DIR is not None:
            return _TRACE_DIR

        out = Path(trace_dir) if trace_dir else Path.cwd() / "otel-traces"
        out.mkdir(parents=True, exist_ok=True)
        spans_path = out / "spans.jsonl"
        if spans_path.exists():
            spans_path.unlink()
        for stale in ("traces.json", "spans.json"):
            path = out / stale
            if path.exists():
                path.unlink()
        _TRACE_DIR = out

        if not _OTEL_AVAILABLE:
            _STARTED = True
            return out

        if capture_content:
            os.environ.setdefault(
                "OTEL_INSTRUMENTATION_GENAI_CAPTURE_MESSAGE_CONTENT", "SPAN_AND_EVENT"
            )

        assert Resource is not None and TracerProvider is not None and BatchSpanProcessor is not None
        assert trace is not None
        resource = Resource.create(
            {
                "service.name": service_name,
                "service.namespace": "moshi-eqa",
            }
        )
        provider = TracerProvider(resource=resource)
        provider.add_span_processor(BatchSpanProcessor(JsonlSpanExporter(out / "spans.jsonl")))

        endpoint = os.environ.get("OTEL_EXPORTER_OTLP_ENDPOINT")
        if endpoint:
            from opentelemetry.exporter.otlp.proto.http.trace_exporter import OTLPSpanExporter

            provider.add_span_processor(BatchSpanProcessor(OTLPSpanExporter(endpoint=endpoint)))

        trace.set_tracer_provider(provider)
        _PROVIDER = provider

        try:
            from opentelemetry.instrumentation.genai.openai import OpenAIInstrumentor
            from opentelemetry.util.genai.types import ContentCapturingMode
        except ImportError:
            # SDK present but GenAI instrumentor optional — agent/tool spans still work.
            pass
        else:
            mode = (
                ContentCapturingMode.SPAN_AND_EVENT if capture_content else ContentCapturingMode.NO_CONTENT
            )
            OpenAIInstrumentor().instrument(content_capturing_mode=mode)

        _STARTED = True
        return out


def get_tracer(name: str = "basic_agent_harness") -> Any:
    if not _OTEL_AVAILABLE or trace is None:
        return _NullTracer()
    setup_otel()
    return trace.get_tracer(name)


def _write_traces_json(spans_path: Path) -> Path | None:
    """Group JSONL spans by trace_id into a single OTEL-style ``traces.json``."""
    if not spans_path.exists():
        return None
    by_trace: dict[str, list[dict[str, Any]]] = {}
    for line in spans_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        span = json.loads(line)
        tid = (span.get("context") or {}).get("trace_id") or "unknown"
        by_trace.setdefault(tid, []).append(span)
    traces = [
        dict(
            resourceSpans=[
                dict(
                    scopeSpans=[
                        dict(
                            spans=sorted(
                                spans,
                                key=lambda s: s.get("start_time") or "",
                            )
                        )
                    ]
                )
            ],
            trace_id=tid,
            span_count=len(spans),
        )
        for tid, spans in by_trace.items()
    ]
    out = spans_path.with_name("traces.json")
    out.write_text(json.dumps(traces, indent=2, ensure_ascii=False), encoding="utf-8")
    spans_json = spans_path.with_name("spans.json")
    flat = [s for t in traces for s in t["resourceSpans"][0]["scopeSpans"][0]["spans"]]
    spans_json.write_text(json.dumps(flat, indent=2, ensure_ascii=False), encoding="utf-8")
    return out


def flush_otel() -> None:
    if _PROVIDER is not None:
        _PROVIDER.force_flush()
    if _TRACE_DIR is not None:
        _write_traces_json(_TRACE_DIR / "spans.jsonl")


def otel_trace_dir() -> Path | None:
    return _TRACE_DIR


def span_attrs_tool(name: str, args: dict[str, Any]) -> dict[str, Any]:
    return {
        "gen_ai.operation.name": "execute_tool",
        "gen_ai.tool.name": name,
        "gen_ai.tool.call.arguments": json.dumps(args)[:8000],
    }


def otel_status_error(message: str) -> Any:
    if Status is None or StatusCode is None:
        return None
    return Status(StatusCode.ERROR, message)


@contextmanager
def maybe_span(tracer: Any, name: str, attributes: dict[str, Any] | None = None) -> Iterator[Any]:
    with tracer.start_as_current_span(name, attributes=attributes or {}) as span:
        yield span
