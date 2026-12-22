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

import fcntl
import os
from pathlib import Path
import subprocess
import threading
from unittest.mock import ANY, MagicMock

import pytest
from pytest_mock import MockerFixture
from typer.testing import CliRunner

from dimos.agents.harness.runtime.load import mcp_server_url
from dimos.agents.mcp.constants import DEFAULT_MCP_PORT, DEFAULT_MCP_URL, mcp_url
from dimos.agents.subcommands import agent
from dimos.agents.subcommands.agent import _build
from dimos.cli import environment
from dimos.cli.dimos import main
from dimos.core import run_registry
from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import global_config
from dimos.core.run_registry import RunEntry


@pytest.fixture
def checkout(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    root = tmp_path / "checkout"
    (root / ".git").mkdir(parents=True)
    monkeypatch.chdir(root)
    monkeypatch.setattr(agent, "DIMOS_PROJECT_ROOT", root)
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(os, "environ", {})
    global_config.model_fields_set.discard("domain_id")
    return root


@pytest.fixture
def exec_node(mocker: MockerFixture) -> MagicMock:
    mocker.patch.object(agent, "_node_argv", side_effect=lambda args: ["node", "cli.js", *args])
    return mocker.patch.object(os, "execve", side_effect=SystemExit(0))


@pytest.fixture
def local_run(checkout: Path) -> RunEntry:
    return RunEntry(
        run_id="local",
        pid=os.getpid(),
        blueprint="test",
        started_at="now",
        log_dir=str(checkout / "logs"),
        cwd=str(checkout),
        domain_id=default_domain_id(checkout),
    )


@pytest.fixture
def foreign_endpoint(checkout: Path) -> None:
    RunEntry(
        run_id="other",
        pid=os.getpid(),
        blueprint="test",
        started_at="now",
        log_dir=str(checkout / "logs"),
        domain_id="other",
        mcp_url=DEFAULT_MCP_URL,
    ).save()


@pytest.mark.usefixtures("foreign_endpoint")
@pytest.mark.parametrize(
    "args",
    [
        ["stop"],
        ["status", "--json"],
        ["version"],
        ["profile-inputs", "demo"],
    ],
    ids=" ".join,
)
def test_agent_commands_work_when_another_run_holds_the_endpoint(
    exec_node: MagicMock, args: list[str]
) -> None:
    result = CliRunner().invoke(main, ["agent", *args])

    assert result.exit_code == 0, result.output
    assert exec_node.call_args.args[1] == ["node", "cli.js", *args]
    assert "DIMOS_MCP_URL" not in exec_node.call_args.args[2]


@pytest.mark.usefixtures("foreign_endpoint")
@pytest.mark.parametrize(
    "words",
    [
        ["help"],
        ["gateway", "--help"],
        ["status", "--help"],
        ["run", "--json", "--help"],
        ["--cwd", ".", "help"],
        ["run", "--profile", "lab", "--help"],
    ],
    ids=" ".join,
)
def test_forwarded_help_without_node(words: list[str], mocker: MockerFixture) -> None:
    mocker.patch.object(agent, "_node_argv", side_effect=AssertionError("started Node"))

    result = CliRunner().invoke(main, ["agent", *words], catch_exceptions=False)

    assert result.exit_code == 0
    assert "profile-inputs" in result.stdout


@pytest.mark.parametrize(
    "words",
    [
        ["run", "--", "--help"],
        ["run", "--cwd", "--help"],
        ["run", "--typo", "--help"],
        ["run", "--json=true", "--help"],
        ["run", "--conversation", "help"],
    ],
    ids=" ".join,
)
def test_non_help_requests_are_forwarded_verbatim(words: list[str], mocker: MockerFixture) -> None:
    argv = mocker.patch.object(agent, "_node_argv", side_effect=SystemExit(0))

    result = CliRunner().invoke(main, ["agent", *words], catch_exceptions=False)

    assert result.exit_code == 0
    argv.assert_called_once_with(words)


@pytest.mark.usefixtures("foreign_endpoint")
@pytest.mark.parametrize(
    "args",
    [[], ["gateway", "--daemon"], ["run", "--", "--help"], ["conversations"]],
    ids=["terminal", "gateway", "literal-help-prompt", "conversations"],
)
def test_gateway_commands_refuse_another_runs_endpoint(
    exec_node: MagicMock, args: list[str]
) -> None:
    result = CliRunner().invoke(main, ["agent", *args])

    assert result.exit_code == 1
    assert "held by another DimOS run" in result.output
    exec_node.assert_not_called()


@pytest.mark.usefixtures("foreign_endpoint")
def test_gateway_host_setting_uses_the_saved_port(
    local_run: RunEntry, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("MCPSERVER__HOST", "127.0.0.1")
    with pytest.raises(BlueprintConfigError, match="held by another DimOS run"):
        mcp_server_url()

    local_run.mcp_url = mcp_url("localhost", DEFAULT_MCP_PORT + 1)
    local_run.save()

    assert agent._node_environment()["DIMOS_MCP_URL"] == mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 1)
    monkeypatch.setenv("MCPSERVER__PORT", str(DEFAULT_MCP_PORT + 2))
    assert mcp_server_url() == mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 2)


def test_gateway_rejects_a_saved_endpoint_on_another_host(
    local_run: RunEntry, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("MCPSERVER__HOST", "127.0.0.1")
    local_run.mcp_url = mcp_url("192.0.2.10", DEFAULT_MCP_PORT + 1)
    local_run.save()

    with pytest.raises(BlueprintConfigError, match="192.0.2.10"):
        mcp_server_url()


@pytest.mark.usefixtures("foreign_endpoint")
def test_agent_rebuild_works_while_another_run_holds_the_endpoint(
    checkout: Path, mocker: MockerFixture
) -> None:
    mocker.patch.object(agent, "_installed", return_value=True)
    npm = mocker.patch.object(agent, "_npm")

    _build(checkout, "node")

    npm.assert_called_once_with("node", ["run", "build"], checkout, ANY)


@pytest.mark.usefixtures("foreign_endpoint")
def test_service_install_stops_gateway_while_another_run_holds_the_endpoint(
    checkout: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(agent, "CONFIG_DIR", checkout / "config" / "dimos")
    stop = ["node", "cli.js", "stop"]
    mocker.patch.object(agent, "_node_argv", return_value=stop)
    mocker.patch.object(agent, "_lingers", return_value=True)
    run = mocker.patch("subprocess.run", return_value=subprocess.CompletedProcess(stop, 0))

    agent.service_install(no_systemctl=False)

    run.assert_any_call(stop, env=ANY)
    run.assert_called_with(["systemctl", "--user", "enable", "--now", agent.SERVICE])


@pytest.mark.parametrize("flag", ["--domain-id", "--zenoh-domain"])
def test_gateway_forwards_domain_flag_over_inherited_aliases(
    checkout: Path, exec_node: MagicMock, flag: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    domain = default_domain_id(checkout)
    aliases = ["DOMAIN_ID", "ZENOH_DOMAIN", "G__DOMAIN_ID", "G__DIMOS_DOMAIN_ID", "g__zenoh-domain"]
    for name in ["DIMOS_DOMAIN_ID", *aliases]:
        monkeypatch.setenv(name, "stale")

    result = CliRunner().invoke(main, [flag, domain, "agent", "gateway"])

    assert result.exit_code == 0, result.output
    child = exec_node.call_args.args[2]
    assert child["DIMOS_DOMAIN_ID"] == domain
    assert set(aliases).isdisjoint(child)
    assert os.environ["DIMOS_DOMAIN_ID"] == "stale"


@pytest.mark.usefixtures("checkout")
def test_gateway_forwards_external_workspace_domain(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)

    child = agent._node_environment()

    assert child["DIMOS_DOMAIN_ID"] == default_domain_id(tmp_path)


def test_gateway_leaves_checkout_default_implicit_until_a_blueprint_pins_it(
    local_run: RunEntry,
) -> None:
    assert "DIMOS_DOMAIN_ID" not in agent._node_environment()
    local_run.domain_id = ""
    local_run.domain_pinned_by_blueprint = True
    local_run.save()

    assert agent._node_environment()["DIMOS_DOMAIN_ID"] == ""


def test_gateway_leaves_the_hosted_domain_implicit_for_restarts(local_run: RunEntry) -> None:
    local_run.domain_id = local_run.run_id
    local_run.mcp_url = mcp_url("127.0.0.1", DEFAULT_MCP_PORT + 1)
    local_run.save()

    child = agent._node_environment()

    assert child["DIMOS_MCP_URL"] == local_run.mcp_url
    assert "DIMOS_DOMAIN_ID" not in child


def test_build_waits_out_another_build_before_using_the_tree(
    tmp_path: Path, mocker: MockerFixture
) -> None:
    package = tmp_path
    (package / "dist").mkdir()
    lock_path = package / "dist" / ".build.lock"
    lock_path.write_text("")
    mocker.patch("dimos.agents.subcommands.agent._installed", return_value=True)
    mocker.patch("dimos.agents.subcommands.agent._built", return_value=True)

    holding = threading.Event()
    release = threading.Event()

    def hold_build_lock() -> None:
        with lock_path.open("w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            holding.set()
            assert release.wait(timeout=5)

    holder = threading.Thread(target=hold_build_lock)
    holder.start()
    assert holding.wait(timeout=5)

    waiter = threading.Thread(target=_build, args=(package, "node"))
    waiter.start()
    try:
        waiter.join(timeout=0.3)
        assert waiter.is_alive()
    finally:
        release.set()
        waiter.join(timeout=5)
        holder.join(timeout=5)
    assert not waiter.is_alive()
    assert not holder.is_alive()


def test_node_environment_drops_what_either_env_file_loaded(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    checkout = tmp_path / "checkout"
    checkout.mkdir()
    (checkout / ".env").write_text("CHECKOUT_KEY=a\nWORKDIR_KEY\nROBOT_IP=10.0.0.1\n")
    (tmp_path / ".env").write_text("WORKDIR_KEY=b\nEXPORTED_KEY=kept\n")
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", checkout)
    # Isolate mutations made by python-dotenv, including the second CLI startup.
    monkeypatch.setattr(os, "environ", {"EXPORTED_KEY": "kept"})
    mocker.patch("dimos.agents.harness.runtime.load.mcp_server_url", return_value="http://mcp")

    environment.load_cli_dotenv()
    assert os.environ["WORKDIR_KEY"] == "b"
    environment.load_cli_dotenv()
    child = agent._node_environment()

    assert "CHECKOUT_KEY" not in child
    assert "WORKDIR_KEY" not in child
    assert environment.DOTENV_KEYS_ENV not in child
    assert child["ROBOT_IP"] == "10.0.0.1"
    assert child["EXPORTED_KEY"] == "kept"


def test_node_environment_keeps_grouped_domain_from_dotenv(
    checkout: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (checkout / ".env").write_text("g__zenoh-domain=alpha\nG__UNRELATED=secret\n")
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    environment.load_cli_dotenv()

    child = agent._node_environment(resolve_mcp=False)

    assert child["g__zenoh-domain"] == "alpha"
    assert "G__UNRELATED" not in child


def test_node_environment_keeps_mcp_settings_from_the_working_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / ".env").write_text("MCPSERVER__PORT=9000\nOPENAI_API_KEY=secret\n")
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.setattr(os, "environ", {})
    environment.load_cli_dotenv()

    child = agent._node_environment()

    assert child["DIMOS_MCP_URL"].endswith(":9000/mcp")
    assert "OPENAI_API_KEY" not in child
    # The gateway starts `dimos agent load` in the checkout, where this .env is not read
    # again. The loader has to dial the same endpoint as the gateway.
    monkeypatch.setattr(os, "environ", child)
    assert mcp_server_url() == child["DIMOS_MCP_URL"]
