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

"""Load the agent's relay bridge, HarnessRuntime and McpServer into the running system."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
import sys
from urllib.parse import urlsplit

from dimos.agents.harness.runtime.constants import JSON
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.mcp.constants import mcp_url
from dimos.agents.mcp.mcp_server import McpServer, McpServerConfig
from dimos.agents.mcp.spec import McpServerSpec
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint
from dimos.core.global_config import global_config
from dimos.core.run_registry import (
    adopt_workspace_pinned_domain,
    list_runs,
    narrow_to_workspace,
    select_run,
)
from dimos.porcelain.dimos import Dimos
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule


@dataclass(frozen=True)
class LoadResult:
    loaded: list[str]
    """Class names this call ran."""
    already: list[str]
    """Class names that were running."""
    mcp_url: str
    """Endpoint to use for this run."""

    def to_json(self) -> dict[str, JSON]:
        return {"loaded": list(self.loaded), "already": list(self.already), "mcp_url": self.mcp_url}


def _configured_blueprint(blueprint: Blueprint) -> Blueprint:
    (atom,) = blueprint.active_blueprints
    scoped = {
        name: value
        for name, value in os.environ.items()
        if name.lower().startswith(f"{atom.name}__")
    }
    parsed = BlueprintConfigParser(blueprint).parse(environ=scoped)
    return atom.module.blueprint(**{**atom.kwargs, **parsed.module_kwargs(atom.name)})


def mcp_server_blueprint() -> Blueprint:
    """McpServer with its MCPSERVER__* environment settings."""
    return _configured_blueprint(McpServer.blueprint())


def mcp_server_url() -> str:
    """The URL that clients on this host dial for the McpServer of mcp_server_blueprint()."""
    (atom,) = mcp_server_blueprint().active_blueprints
    config = McpServerConfig(**atom.kwargs)
    default_url = mcp_url(config.host, config.port)
    if "port" not in atom.kwargs:
        adopt_workspace_pinned_domain(global_config)
        target_domain = global_config.domain_id
        scoped_runs = narrow_to_workspace(
            list_runs(
                alive_only=True,
                domain_id=target_domain,
                include_legacy="domain_id" not in global_config.model_fields_set,
            )
        )
        runs = [run for run in scoped_runs if run.mcp_url]
        entry = select_run(runs, domain_id=target_domain)
        if entry is not None and entry.mcp_url:
            if "host" not in atom.kwargs:
                return entry.mcp_url
            dialed = mcp_url(config.host, urlsplit(entry.mcp_url).port or config.port)
            if not _reaches(dialed, entry.mcp_url):
                raise BlueprintConfigError(
                    f"MCPSERVER__HOST={config.host} does not match the running McpServer "
                    f"at {entry.mcp_url}."
                )
            return dialed
        scoped_ids = {run.run_id for run in scoped_runs}
        other_runs = [run for run in list_runs(alive_only=True) if run.run_id not in scoped_ids]
        for other in other_runs:
            if other.mcp_url and _reaches(default_url, other.mcp_url):
                raise BlueprintConfigError(
                    f"Default MCP endpoint {default_url} is held by another DimOS run "
                    f"({other.blueprint}, domain {other.domain_id!r}). "
                    "Run `dimos agent load` first or set MCPSERVER__PORT."
                )
    return default_url


def _record_run_mcp_url(url: str) -> None:
    """Persist a dynamically loaded McpServer's URL onto the active run's registry entry."""
    adopt_workspace_pinned_domain(global_config)
    target_domain = global_config.domain_id
    scoped_runs = narrow_to_workspace(
        list_runs(
            alive_only=True,
            domain_id=target_domain,
            include_legacy="domain_id" not in global_config.model_fields_set,
        )
    )
    entry = select_run(scoped_runs, domain_id=target_domain)
    if entry is not None and entry.mcp_url != url:
        entry.mcp_url = url
        entry.save()


def _reaches(dialed: str, served: str) -> bool:
    """Whether a client that dials `dialed` reaches the server whose mcp_url() is `served`.

    A wildcard bind serves "localhost", which every address of this host reaches, and the
    loopback names stand for each other.
    """
    client, server = urlsplit(dialed), urlsplit(served)
    loopback = {"localhost", "127.0.0.1", "::1"}
    return client.port == server.port and (
        client.hostname == server.hostname
        or server.hostname == "localhost"
        or {client.hostname, server.hostname} <= loopback
    )


def load() -> LoadResult:
    """Ensure the relay bridge, HarnessRuntime and McpServer are running.

    Raises when the running system's McpServer serves an endpoint that `dimos agent` does
    not dial.
    """
    app = Dimos.connect()
    try:
        modules = app.list_modules()
        running = {info.class_name for info in modules}
        dialed = None
        if McpServer.__name__ in running:
            served = app.find_module_by_spec(McpServerSpec).mcp_url()
            dialed = mcp_server_url()
            if not _reaches(dialed, served):
                raise RuntimeError(
                    f"The running McpServer serves {served}, but the agent dials {dialed}. "
                    "Give `dimos agent` the system's MCPSERVER__HOST and MCPSERVER__PORT."
                )
        loaded: list[str] = []
        already: list[str] = []
        bridge = next(
            (info for info in modules if any(rpc.name == "relay_endpoint" for rpc in info.rpcs)),
            None,
        )
        for cls in (RelayBridgeModule, HarnessRuntime, McpServer):
            if cls is RelayBridgeModule and bridge is not None:
                already.append(bridge.class_name or bridge.name)
                continue
            if cls.__name__ in running:
                already.append(cls.__name__)
                continue
            try:
                if cls is RelayBridgeModule:
                    app.run(
                        _configured_blueprint(
                            cls.blueprint(rtc=False, open_browser=False, web_build=False)
                        )
                    )
                else:
                    app.run(mcp_server_blueprint() if cls is McpServer else cls)
            except BaseException:
                # A module whose start() failed stays deployed; unloaded, the next load retries it.
                if cls.__name__ in {info.class_name for info in app.list_modules()}:
                    app.unload(cls)
                raise
            loaded.append(cls.__name__)
        if dialed is None:
            dialed = app.find_module_by_spec(McpServerSpec).mcp_url()
            _record_run_mcp_url(dialed)
        return LoadResult(loaded, already, dialed)
    finally:
        app.stop()


def main() -> int:
    """Print the result as one JSON line on stdout. Everything else goes to stderr."""
    stdout = os.dup(1)
    os.dup2(2, 1)
    try:
        try:
            result = load()
        except Exception as error:
            print(f"dimos agent load: {type(error).__name__}: {error}", file=sys.stderr)
            return 1
        os.write(stdout, (json.dumps(result.to_json()) + "\n").encode())
        return 0
    finally:
        os.close(stdout)
