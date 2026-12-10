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
import threading

from dimos.agents.harness.runtime.load import mcp_server_url
from dimos.agents.subcommands import agent
from dimos.agents.subcommands.agent import _build
from dimos.cli import environment


def test_build_waits_out_another_build_before_using_the_tree(tmp_path: Path, mocker) -> None:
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
    tmp_path: Path, monkeypatch, mocker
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


def test_node_environment_keeps_mcp_settings_from_the_working_directory(
    tmp_path: Path, monkeypatch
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
