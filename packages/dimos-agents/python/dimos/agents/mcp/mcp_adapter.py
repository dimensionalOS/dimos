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

"""Lightweight MCP JSON-RPC client adapter.

``McpAdapter`` provides a typed Python interface to a running MCP server.
It is used by:

* The ``dimos mcp`` CLI commands
* Integration / e2e tests
* Any code that needs to talk to a local MCP server

Usage::

    adapter = McpAdapter("http://localhost:9990/mcp")
    adapter.wait_for_ready(timeout=10)
    tools = adapter.list_tools()
    result = adapter.call_tool("echo", {"message": "hi"})
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Any
from urllib.parse import urlsplit
import uuid

import requests

from dimos.agents.mcp.arguments import require_tool_arguments
from dimos.agents.mcp.constants import DEFAULT_MCP_TIMEOUT, DEFAULT_MCP_URL
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.core.run_registry import RunEntry

logger = setup_logger()

_LOOPBACK_HOSTS = frozenset({"localhost", "127.0.0.1", "::1"})


def _same_endpoint(url_a: str, url_b: str) -> bool:
    first_url, second_url = urlsplit(url_a), urlsplit(url_b)
    return first_url.port == second_url.port and (
        first_url.hostname == second_url.hostname
        or {first_url.hostname, second_url.hostname} <= _LOOPBACK_HOSTS
    )


class McpError(Exception):
    """Raised when an MCP request or tool call fails."""

    def __init__(self, message: str, code: int | None = None) -> None:
        self.code = code
        super().__init__(message)


def tool_content_text(content: list[dict[str, Any]]) -> str:
    """Join the text blocks of an MCP response in wire order."""
    return "\n".join(item.get("text", "") for item in content if item.get("type") == "text")


def checked_tool_content(name: str, result: dict[str, Any]) -> list[dict[str, Any]]:
    """Return content blocks on success and raise with the tool's diagnostic on failure."""
    content: list[dict[str, Any]] = result.get("content", [])
    if result.get("isError"):
        raise McpError(tool_content_text(content) or f"Tool '{name}' failed")
    return content


class McpAdapter:
    """Thin JSON-RPC client for a running MCP server."""

    def __init__(self, url: str | None = None, timeout: int | None = None) -> None:
        self.url = DEFAULT_MCP_URL if url is None else url
        self.timeout = DEFAULT_MCP_TIMEOUT if timeout is None else timeout

    def call(self, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        """Send a JSON-RPC request and return the parsed response.

        Raises ``requests.ConnectionError`` if the server is unreachable.
        """
        payload: dict[str, Any] = {
            "jsonrpc": "2.0",
            "id": str(uuid.uuid4()),
            "method": method,
        }
        if params:
            payload["params"] = params

        resp = requests.post(self.url, json=payload, timeout=self.timeout)
        try:
            resp.raise_for_status()
        except requests.HTTPError as e:
            raise McpError(f"HTTP {resp.status_code}: {e}") from e
        return resp.json()  # type: ignore[no-any-return]

    def initialize(self) -> dict[str, Any]:
        """Send ``initialize`` and return server info."""
        return self.call("initialize")

    def list_tools(self) -> list[dict[str, Any]]:
        """Return the list of available tools."""
        result = self._unwrap(self.call("tools/list"))
        return result.get("tools", [])  # type: ignore[no-any-return]

    def call_tool(self, name: str, arguments: dict[str, Any] | None = None) -> dict[str, Any]:
        """Call a tool by name and return the result dict."""
        args = {} if arguments is None else require_tool_arguments(arguments)
        return self._unwrap(self.call("tools/call", {"name": name, "arguments": args}))

    def call_tool_text(self, name: str, arguments: dict[str, Any] | None = None) -> str:
        """Return the first content item as text, raising McpError if the tool failed."""
        texts = self.call_tool_texts(name, arguments)
        return texts[0] if texts else ""

    def call_tool_texts(self, name: str, arguments: dict[str, Any] | None = None) -> list[str]:
        """Return all content items as text, raising McpError if the tool failed."""
        result = self.call_tool(name, arguments)
        return [item.get("text", str(item)) for item in checked_tool_content(name, result)]

    def wait_for_ready(self, timeout: float = 10.0, interval: float = 0.5) -> bool:
        """Poll until the MCP server responds, or return False on timeout."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                resp = requests.post(
                    self.url,
                    json={"jsonrpc": "2.0", "id": "probe", "method": "initialize"},
                    timeout=2,
                )
                if resp.status_code == 200:
                    return True
            except requests.ConnectionError:
                pass
            time.sleep(interval)
        return False

    def wait_for_down(self, timeout: float = 10.0, interval: float = 0.5) -> bool:
        """Poll until the MCP server stops responding."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                requests.post(
                    self.url,
                    json={"jsonrpc": "2.0", "id": "probe", "method": "initialize"},
                    timeout=1,
                )
            except (requests.ConnectionError, requests.ReadTimeout):
                return True
            time.sleep(interval)
        return False

    @classmethod
    def from_run_entry(
        cls,
        entry: RunEntry | None = None,
        timeout: int | None = None,
        *,
        domain_id: str | None = None,
    ) -> McpAdapter:
        """Create an adapter from a RunEntry, or discover the newest run serving MCP
        for the active domain (or *domain_id*).

        Falls back to the default URL if no entry is found.
        """
        if entry is None:
            from dimos.core.global_config import global_config
            from dimos.core.run_registry import (
                adopt_workspace_pinned_domain,
                list_runs,
                narrow_to_workspace,
                select_run,
            )

            if domain_id is None:
                adopt_workspace_pinned_domain(global_config)
            include_legacy = domain_id is None and "domain_id" not in global_config.model_fields_set
            target_domain = global_config.domain_id if domain_id is None else domain_id
            # Narrow to this workspace BEFORE filtering by mcp_url so a checkout whose
            # run has no MCP never falls over onto a sibling checkout sharing domain "".
            domain_runs = narrow_to_workspace(
                list_runs(
                    alive_only=True,
                    domain_id=target_domain,
                    include_legacy=include_legacy,
                )
            )
            runs = [run for run in domain_runs if run.mcp_url]
            entry = select_run(runs, domain_id=target_domain)

            if entry is None:
                domain_run_ids = {run.run_id for run in domain_runs}
                other_runs = [
                    run for run in list_runs(alive_only=True) if run.run_id not in domain_run_ids
                ]
                if not domain_runs and other_runs:
                    other_desc = ", ".join(
                        f"{run.blueprint} (domain {run.domain_id!r})" for run in other_runs
                    )
                    raise McpError(
                        f"No running DimOS instance found in domain {target_domain!r}. "
                        f"Running in other domains (pass --domain-id <domain> to target): "
                        f"{other_desc}."
                    )
                if domain_runs and any(
                    run.mcp_url and _same_endpoint(run.mcp_url, DEFAULT_MCP_URL)
                    for run in other_runs
                ):
                    raise McpError(
                        f"{domain_runs[-1].blueprint} is running in domain {target_domain!r}, "
                        "but no MCP endpoint is recorded."
                    )

        if entry is not None and entry.mcp_url:
            return cls(url=entry.mcp_url, timeout=timeout)

        return cls(timeout=timeout)

    @staticmethod
    def _unwrap(response: dict[str, Any]) -> dict[str, Any]:
        """Extract the ``result`` from a JSON-RPC response, raising on error."""
        if "error" in response:
            err = response["error"]
            msg = err.get("message", str(err)) if isinstance(err, dict) else str(err)
            raise McpError(msg, code=err.get("code") if isinstance(err, dict) else None)
        return response.get("result", {})  # type: ignore[no-any-return]

    def __repr__(self) -> str:
        return f"McpAdapter(url={self.url!r})"
