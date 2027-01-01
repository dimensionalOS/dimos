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

import json
import os
from pathlib import Path
from urllib.parse import urlsplit

from dimos.agents.annotation import skill
from dimos.agents.harness.runtime.harness_runtime import HarnessRuntime
from dimos.agents.mcp.constants import DEFAULT_MCP_PORT
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.e2e_tests.domain_isolation.domain_lab import (
    CLI,
    HERE,
    PYTHON,
    DomainLab,
    eventually,
    free_endpoint,
    zenoh_session,
)


class WorkspaceIdentity(Module):
    @rpc
    def relay_endpoint(self) -> None:
        return None

    @skill
    def workspace_identity(self) -> str:
        """Return the identity of this test workspace."""
        return os.environ["DOMAIN_E2E_ROBOT"]


harness = autoconnect(WorkspaceIdentity.blueprint(), HarnessRuntime.blueprint()).global_config(
    domain_id=""
)
harness_mcp = autoconnect(harness, McpServer.blueprint()).global_config(domain_id="")


class AgentEndpointTests(DomainLab):
    blueprints = {
        "harness": "harness_fixture:harness",
        "harness-mcp": "harness_fixture:harness_mcp",
    }

    def test_load_records_own_bound_port_and_keeps_sibling_endpoint(self) -> None:
        endpoint = free_endpoint()
        with zenoh_session("router", endpoint):
            sibling_env = {"ZENOH_CONNECT": endpoint, "DOMAIN_E2E_ROBOT": "B-ONLY"}
            second = self.stack("harness-mcp", self.beta, env=sibling_env)
            self.ready(second, "served-url", cwd=self.beta, env=sibling_env)
            sibling_url = self.client("served-url", cwd=self.beta, env=sibling_env)
            self.assertEqual(urlsplit(sibling_url).port, DEFAULT_MCP_PORT)
            first = self.stack("harness", self.alpha, env={"DOMAIN_E2E_ROBOT": "A-ONLY"})
            self.ready(first, "coordinator", "list_modules", cwd=self.alpha)

            def entries() -> dict[str, str | None]:
                paths = (Path(self.env["XDG_STATE_HOME"]) / "dimos" / "runs").glob("*.json")
                return {
                    row["cwd"]: row["mcp_url"]
                    for row in (json.loads(path.read_text()) for path in paths)
                }

            before = {str(self.alpha): None, str(self.beta): sibling_url}
            eventually(lambda: self.assertEqual(entries(), before))
            refused = self.execute(
                [PYTHON, str(HERE / "domain_client.py"), "launcher-url"],
                cwd=self.alpha,
                check=False,
            )
            self.assertNotEqual(refused.returncode, 0, refused.stdout)
            self.assertIn("held by another DimOS run", refused.stdout)
            host_only = {"MCPSERVER__HOST": "127.0.0.1"}
            loaded = self.client("load", cwd=self.alpha, env=host_only)
            self.assertEqual(loaded["loaded"], ["McpServer"])
            self.assertCountEqual(loaded["already"], ["WorkspaceIdentity", "HarnessRuntime"])
            own_url = self.client("served-url", cwd=self.alpha)
            self.assertNotEqual(own_url, sibling_url)
            self.assertEqual(loaded["mcp_url"], own_url)
            self.assertEqual(entries(), {str(self.alpha): own_url, str(self.beta): sibling_url})
            self.assertEqual(self.client("launcher-url", cwd=self.alpha), own_url)
            self.assertEqual(self.client("launcher-url", cwd=self.alpha, env=host_only), own_url)
            self.assertEqual(self.client("load", cwd=self.alpha, env=host_only)["mcp_url"], own_url)
            for cwd, env, marker in (
                (self.alpha, {}, "A-ONLY"),
                (self.beta, sibling_env, "B-ONLY"),
            ):
                result = self.execute([CLI, "mcp", "call", "workspace_identity"], cwd=cwd, env=env)
                self.assertIn(marker, result.stdout)
            already = self.client("load", cwd=self.beta, env=sibling_env)
            self.assertEqual(already["loaded"], [])
            self.assertCountEqual(
                already["already"], ["WorkspaceIdentity", "HarnessRuntime", "McpServer"]
            )
            mismatch = self.execute(
                [PYTHON, str(HERE / "domain_client.py"), "load"],
                cwd=self.beta,
                env=sibling_env | {"MCPSERVER__PORT": "1"},
                check=False,
            )
            self.assertNotEqual(mismatch.returncode, 0)
            self.assertIn(f"serves {sibling_url}", mismatch.stdout)
