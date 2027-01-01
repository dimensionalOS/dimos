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

"""Smoke test of an installed dimos-agents.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
It serves a skill through the MCP server and calls it, without a model.
"""

import json
from pathlib import Path
import socket
import subprocess
import sys

# uvx starts the server under this name, the one of the package.
DIMOS = Path(sys.executable).with_name("dimos-agents")
# The server answers a few seconds after the start. A hanging command must not hang the check.
TIMEOUT = 120


def dimos(*arguments: str, capture: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run([DIMOS, *arguments], capture_output=capture, text=True, timeout=TIMEOUT)


def free_port() -> int:
    """A port that no other dimos on the machine uses, as 9990 may be taken."""
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return int(probe.getsockname()[1])


if __name__ == "__main__":
    port = str(free_port())
    run = ("run", "mcp-server", "demo-calculator-skill", "--mcpserver.port", port, "--daemon")
    # Not captured: the daemon keeps the pipes of the command that started it.
    dimos("--viewer", "none", *run, capture=False).check_returncode()
    try:
        listed = dimos("mcp", "list-tools")
        assert listed.returncode == 0, listed.stderr
        names = [tool["name"] for tool in json.loads(listed.stdout)]
        print(f"MCP tools on port {port}: {names}")
        assert "sum_numbers" in names
        answer = dimos("mcp", "call", "sum_numbers", "--arg", "n1=100", "--arg", "n2=20")
        assert answer.stdout.strip() == "120", answer.stdout + answer.stderr
    finally:
        dimos("stop", capture=False).check_returncode()

    # The navigation skills need the models of dimos-models, which this package does not require.
    missing = dimos("--viewer", "none", "run", "navigation-skill-container")
    print(missing.stderr.strip().splitlines()[-1])
    assert missing.returncode != 0
    assert "needs dimos-models: pip install dimos-models" in missing.stderr
