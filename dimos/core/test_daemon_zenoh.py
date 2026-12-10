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

"""E2e regression test for issue #3395: `dimos run --daemon` with zenoh.

Everything runs in subprocesses: the daemon must survive a real double fork
(zenoh's tokio runtime does not survive fork, so the daemon process must not
inherit any zenoh state), and the client must be a genuinely separate process.
This also keeps zenoh threads out of the pytest process.

Assumption: the zenoh `Coordinator/*` RPC keys are host-global over loopback
multicast (not namespaced per run). Since zenoh became the default, several
other tests serve a Coordinator too; what keeps them from answering this one's
probe is the per-worker scouting group conftest pins (`ZENOH_SCOUT_ADDR`),
with `--dist=loadfile` keeping this file on a single xdist worker.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest

_CLIENT = """
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC

client = CoordinatorRPC.connect(timeout=30)
print(client.call("ping"))
client.stop()
"""


def _sweep_leftover_daemons(state_dir: Path) -> None:
    """Kill any daemon process group a failed run left behind."""
    for entry_path in state_dir.glob("dimos/runs/*.json"):
        try:
            pid = json.loads(entry_path.read_text())["pid"]
        except (json.JSONDecodeError, KeyError, OSError):
            continue
        for sig in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(os.getpgid(pid), sig)
            except (ProcessLookupError, PermissionError):
                break
            time.sleep(1.0)


@pytest.mark.parametrize(
    "blueprint",
    [
        "demo-mcp-stress-test",
        # Go2 replay needs go2_short.db, exceeding the standard CI LFS limit.
        pytest.param("unitree-go2-basic", marks=pytest.mark.self_hosted),
    ],
)
def test_daemon_serves_coordinator_ping_over_zenoh(
    tmp_path: Path, blueprint: str, unused_tcp_port: int
) -> None:
    env = os.environ | {
        "DIMOS_TRANSPORT": "zenoh",
        # Never touch the developer's real registry/config, even without xdist.
        "XDG_STATE_HOME": str(tmp_path / "state"),
        "XDG_CONFIG_HOME": str(tmp_path / "config"),
    }
    cwd = None
    if blueprint == "demo-mcp-stress-test":
        # Exercise a dotenv-only registry path without reading/writing the
        # developer's .env. The CLI reads the temporary working directory's file.
        (tmp_path / "dimos").symlink_to(Path(__file__).resolve().parents[1])
        (tmp_path / ".env").write_text(f"XDG_STATE_HOME={env.pop('XDG_STATE_HOME')}\n")
        env.pop("PYTEST_VERSION", None)
        env["HOME"] = str(tmp_path / "home")
        env["PYTHONPATH"] = os.pathsep.join([str(tmp_path), env.get("PYTHONPATH", "")])
        cwd = tmp_path
    # File, not pipe: the daemon's forkserver inherits the CLI's stdout/stderr
    # and holds them open forever, so a pipe would block subprocess.run.
    run_log = tmp_path / "run.log"
    try:
        with run_log.open("w") as log:
            run = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "--replay",
                    "run",
                    blueprint,
                    "--daemon",
                    *(
                        ["--mcpserver.port", str(unused_tcp_port)]
                        if blueprint == "demo-mcp-stress-test"
                        else []
                    ),
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                env=env,
                cwd=cwd,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=120,
            )
        assert run.returncode == 0, f"dimos run --daemon failed:\n{run_log.read_text()}"

        client = subprocess.run(
            [sys.executable, "-c", _CLIENT],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=60,
        )
        assert "pong" in client.stdout, (
            f"Coordinator/ping unreachable from an out-of-process zenoh client:\n"
            f"{client.stdout}\n{client.stderr}"
        )
        status = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "status"],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=30,
        )
        assert blueprint in status.stdout, status.stdout + status.stderr
        if blueprint == "demo-mcp-stress-test":
            endpoint = f"http://127.0.0.1:{unused_tcp_port}/mcp"
            assert endpoint in run_log.read_text()
            assert endpoint in status.stdout
        assert list((tmp_path / "state/dimos/runs").glob("*.json"))
    finally:
        stopped = subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", "stop"],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=60,
        )
        _sweep_leftover_daemons(tmp_path / "state")
        _sweep_leftover_daemons(tmp_path / "home/.local/state")
    assert stopped.returncode == 0, stopped.stdout + stopped.stderr
