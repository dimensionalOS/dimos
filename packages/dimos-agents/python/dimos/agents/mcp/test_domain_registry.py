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

"""Which run's MCP endpoint the clients of agents pick, by domain and checkout."""

from pathlib import Path
import sys

import pytest

from dimos.agents.harness.runtime.load import mcp_server_url
from dimos.agents.mcp.constants import DEFAULT_MCP_PORT, DEFAULT_MCP_URL, mcp_url
from dimos.agents.mcp.mcp_adapter import McpAdapter, McpError
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.domain_id import default_domain_id
from dimos.core.run_registry import get_most_recent
from dimos.utils.testing.domain_process import (
    run_cli_with_state,
    run_domain_probe,
    run_in_workspace,
    write_run_entry,
)

LOCAL_ENDPOINT = mcp_url("127.0.0.1", DEFAULT_MCP_PORT)


def _selected_runs() -> tuple[str, str, str]:
    newest = get_most_recent(alive_only=True)
    assert newest is not None
    return McpAdapter.from_run_entry().url, mcp_server_url(), newest.run_id


@pytest.mark.parametrize("hosted", [False, True], ids=["default", "hosted"])
def test_grouped_domain_selects_the_requested_run_for_clients(tmp_path: Path, hosted: bool) -> None:
    state = tmp_path / "state"
    workspace_domain = "workspace-run" if hosted else default_domain_id(tmp_path)
    write_run_entry(state, "workspace-run", cwd=str(tmp_path), domain_id=workspace_domain)
    endpoint = mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 1)
    write_run_entry(state, "alpha-run", cwd=str(tmp_path), domain_id="alpha", mcp_url=endpoint)
    environment = {"G__DOMAIN_ID": "alpha"}

    status = run_in_workspace(
        [sys.executable, "-m", "dimos.cli.dimos", "status"], cwd=tmp_path, env=environment
    )

    assert status.returncode == 0, status.stdout
    assert "Run ID:    alpha-run" in status.stdout
    assert run_domain_probe(_selected_runs, cwd=tmp_path, env=environment)[:2] == [
        endpoint,
        endpoint,
    ]


def test_hosted_run_is_discovered_only_in_its_checkout(tmp_path: Path) -> None:
    state = tmp_path / "state"
    checkout = tmp_path / "checkout"
    (checkout / ".git").mkdir(parents=True)
    sub = checkout / "sub"
    sub.mkdir()
    hosted = "20261215-222000-beef-hosted"
    url = mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 1)
    write_run_entry(state, hosted, cwd=str(checkout), domain_id=hosted, mcp_url=url)

    assert f"Run ID:    {hosted}" in run_cli_with_state(sub, state, "status")
    env = {"XDG_STATE_HOME": str(state)}
    assert run_domain_probe(_selected_runs, cwd=sub, env=env) == [url, url, hosted]
    assert "No running" in run_cli_with_state(tmp_path, state, "status")
    assert "No running" in run_cli_with_state(sub, state, "--domain-id", "other", "status")
    write_run_entry(state, "default", cwd=str(checkout), domain_id=default_domain_id(checkout))
    assert "Run ID:    default" in run_cli_with_state(sub, state, "status")


def _check_sibling_endpoint(sibling: str) -> None:
    if sibling == LOCAL_ENDPOINT:
        with pytest.raises(McpError, match="no MCP endpoint is recorded"):
            McpAdapter.from_run_entry()
        with pytest.raises(BlueprintConfigError, match="held by another DimOS run"):
            mcp_server_url()
    else:
        assert McpAdapter.from_run_entry().url == DEFAULT_MCP_URL
        assert mcp_server_url() == LOCAL_ENDPOINT


def test_same_domain_selects_local_run_before_looking_for_endpoint(tmp_path: Path) -> None:
    state = tmp_path / "state"
    checkout_a, checkout_b = (tmp_path / name for name in ("a", "b"))
    for path in (checkout_a, checkout_b):
        (path / ".git").mkdir(parents=True)
    sub = checkout_a / "subdir"
    sub.mkdir()
    common = {"domain_id": "", "domain_pinned_by_blueprint": True}
    url_a = LOCAL_ENDPOINT
    url_b = mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 1)
    write_run_entry(state, "run-a", cwd=str(checkout_a), mcp_url=url_a, **common)
    write_run_entry(state, "run-b", cwd=str(checkout_b), mcp_url=url_b, **common)
    env = {"XDG_STATE_HOME": str(state)}
    for cwd, own, other, url in (
        (sub, "run-a", "run-b", url_a),
        (checkout_b, "run-b", "run-a", url_b),
    ):
        result = run_cli_with_state(cwd, state, "status")
        assert own in result and other not in result
        assert run_domain_probe(_selected_runs, cwd=cwd, env=env) == [url, url, "run-b"]
    write_run_entry(state, "run-a", cwd=str(checkout_a), **common)
    for sibling in (url_b, url_a):
        write_run_entry(state, "run-b", cwd=str(checkout_b), mcp_url=sibling, **common)
        run_domain_probe(_check_sibling_endpoint, sibling, cwd=sub, env=env)


def _check_discovery_without_local_server() -> None:
    with pytest.raises(McpError, match="No running DimOS instance found in domain 'outside'"):
        McpAdapter.from_run_entry(domain_id="outside")
    with pytest.raises(McpError, match="no MCP endpoint is recorded"):
        McpAdapter.from_run_entry(domain_id="local")


def test_discovery_refuses_other_domains_endpoint(tmp_path: Path) -> None:
    state = tmp_path / "state"
    write_run_entry(state, "other", domain_id="sibling", mcp_url=LOCAL_ENDPOINT)
    write_run_entry(state, "local", domain_id="local")
    run_domain_probe(_check_discovery_without_local_server, cwd=tmp_path)


def _check_legacy_endpoint() -> None:
    with pytest.raises(McpError, match="No running DimOS instance found in domain 'robot2'"):
        McpAdapter.from_run_entry(domain_id="robot2")
    for domain in ("", None):
        assert McpAdapter.from_run_entry(domain_id=domain).url == LOCAL_ENDPOINT


def test_legacy_registry_entry_has_no_named_domain(tmp_path: Path) -> None:
    state = tmp_path / "state"
    write_run_entry(state, "legacy-run", mcp_url=LOCAL_ENDPOINT)
    assert "No running DimOS instance in domain 'robot2'" in run_cli_with_state(
        tmp_path, state, "--domain-id", "robot2", "status"
    )
    assert "legacy-run" in run_cli_with_state(tmp_path, state, "--domain-id", "", "status")
    run_domain_probe(_check_legacy_endpoint, cwd=tmp_path)
