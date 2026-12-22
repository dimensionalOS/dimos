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


import json
from pathlib import Path
import subprocess
import sys

from dimos.core.domain_id import default_domain_id
from dimos.core.testing import run_daemon_over_zenoh
from dimos.utils.testing.domain_process import (
    clean_env,
    make_git_worktrees,
    parse_probe_json,
    sweep_leftover_daemons,
)


def test_daemon_reports_its_mcp_endpoint(tmp_path: Path, unused_tcp_port: int) -> None:
    run_log, status = run_daemon_over_zenoh(
        tmp_path, "demo-mcp-stress-test", "--mcpserver.port", str(unused_tcp_port), dotenv=True
    )

    endpoint = f"http://127.0.0.1:{unused_tcp_port}/mcp"
    assert endpoint in run_log
    assert endpoint in status


def test_daemons_in_sibling_worktrees_isolate_registry_mcp_and_restart(tmp_path: Path) -> None:
    """Two real `dimos run --daemon` stacks in sibling worktrees isolate status/stop/restart/MCP."""
    repo_a, sub_a, worktree_b, outside = make_git_worktrees(tmp_path)
    domain_a = default_domain_id(repo_a)
    domain_b = default_domain_id(worktree_b)

    state_dir = tmp_path / "state"
    config_dir = tmp_path / "config"
    # Pop MCPSERVER__PORT so both daemons exercise real default-port binding + fallback.
    base_env = clean_env(
        {
            "DIMOS_TRANSPORT": "zenoh",
            "XDG_STATE_HOME": str(state_dir),
            "XDG_CONFIG_HOME": str(config_dir),
        },
        strip={"MCPSERVER__PORT"},
    )

    def _run_daemon(cwd: Path, log_path: Path) -> str:
        with log_path.open("w") as log:
            res = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "dimos.cli.dimos",
                    "run",
                    "demo-mcp-stress-test",
                    "--daemon",
                    "--viewer",
                    "none",
                    "--n-workers",
                    "1",
                ],
                cwd=cwd,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        output = log_path.read_text()
        assert res.returncode == 0, output
        return output

    def _cli(args: list[str], *, cwd: Path, check: bool = True) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, "-m", "dimos.cli.dimos", *args],
            cwd=cwd,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=check,
        )

    def _worker_pid_via_bus(cwd: Path) -> str:
        res = subprocess.run(
            [
                sys.executable,
                "-c",
                (
                    "import json\n"
                    "from dimos.porcelain.dimos import Dimos\n"
                    "app = Dimos.connect(timeout=10.0)\n"
                    "try:\n"
                    "    info = app.get_module('StressTestModule').info()\n"
                    "    print('PROBE_JSON:' + json.dumps({'info': info}))\n"
                    "finally:\n"
                    "    app.stop()\n"
                ),
            ],
            cwd=cwd,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        return str(parse_probe_json(res.stdout)["info"])

    try:
        out_a = _run_daemon(repo_a, tmp_path / "daemon_a.log")
        out_b = _run_daemon(worktree_b, tmp_path / "daemon_b.log")
        assert f"Domain:    {domain_a}" in out_a
        assert f"Domain:    {domain_b}" in out_b

        entries = {
            data["domain_id"]: data
            for data in (
                json.loads(path.read_text()) for path in state_dir.glob("dimos/runs/*.json")
            )
        }
        assert set(entries) == {domain_a, domain_b}
        entry_a, entry_b = entries[domain_a], entries[domain_b]
        assert entry_a["mcp_url"] and entry_b["mcp_url"]
        assert entry_a["mcp_url"] != entry_b["mcp_url"]

        # Daemon B must have bound a fallback MCP port cleanly without Errno 98 in its log.
        b_log = Path(entry_b["log_dir"]) / "main.jsonl"
        if b_log.exists():
            assert "Errno 98" not in b_log.read_text()

        # `dimos status` binds to the caller's checkout/subdirectory domain.
        status_a = _cli(["status"], cwd=sub_a).stdout
        assert entry_a["run_id"] in status_a and entry_b["run_id"] not in status_a
        status_b = _cli(["status"], cwd=worktree_b).stdout
        assert entry_b["run_id"] in status_b and entry_a["run_id"] not in status_b

        status_out = _cli(["status"], cwd=outside).stdout
        assert "Running in other domains" in status_out
        assert domain_a in status_out and domain_b in status_out

        # `dimos status --all` / `-a` lists every running instance regardless of active domain.
        for cwd, flag in ((sub_a, "--all"), (worktree_b, "-a"), (outside, "--all")):
            all_out = _cli(["status", flag], cwd=cwd).stdout
            for entry in (entry_a, entry_b):
                assert entry["run_id"] in all_out
                assert f"PID:       {entry['pid']}" in all_out
                assert f"Domain:    {entry['domain_id']}" in all_out
                assert f"MCP:       {entry['mcp_url']}" in all_out

        # `dimos mcp call info` in each worktree reaches THAT worktree's StressTestModule worker.
        bus_info_a = _worker_pid_via_bus(sub_a)
        bus_info_b = _worker_pid_via_bus(worktree_b)
        assert bus_info_a != bus_info_b
        assert bus_info_a in _cli(["mcp", "call", "info"], cwd=sub_a).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout

        # From outside (no run in its domain), `dimos mcp call` must NOT fall back to A's port 9990.
        mcp_out = _cli(["mcp", "call", "info"], cwd=outside, check=False)
        assert mcp_out.returncode != 0
        assert bus_info_a not in mcp_out.stdout
        assert domain_a in mcp_out.stderr and domain_b in mcp_out.stderr

        # In the second worktree (fallback MCP port), agent harness discovery and `load()` match B.
        harness_check = subprocess.run(
            [
                sys.executable,
                "-c",
                (
                    "import json\n"
                    "from dimos.agents.harness.runtime.load import _reaches, mcp_server_url\n"
                    "from dimos.agents.mcp.spec import McpServerSpec\n"
                    "from dimos.porcelain.dimos import Dimos\n"
                    "app = Dimos.connect(timeout=10.0)\n"
                    "try:\n"
                    "    served = app.find_module_by_spec(McpServerSpec).mcp_url()\n"
                    "    dialed = mcp_server_url()\n"
                    "    result = {'served': served, 'dialed': dialed, 'reaches': _reaches(dialed, served)}\n"
                    "    print('PROBE_JSON:' + json.dumps(result))\n"
                    "finally:\n"
                    "    app.stop()\n"
                ),
            ],
            cwd=worktree_b,
            env=base_env,
            capture_output=True,
            text=True,
            timeout=30,
            check=True,
        )
        harness_info = parse_probe_json(harness_check.stdout)
        assert harness_info["dialed"] == entry_b["mcp_url"]
        assert harness_info["served"] == entry_b["mcp_url"]
        assert harness_info["reaches"] is True

        # `dimos stop` from outside without --domain-id refuses to stop A or B.
        stop_out = _cli(["stop"], cwd=outside, check=False)
        assert stop_out.returncode != 0
        assert domain_a in stop_out.stderr and domain_b in stop_out.stderr

        # `dimos --domain-id <domain_a> restart` from outside preserves domain_a (not outside's).
        restart_log = tmp_path / "restart_a.log"
        with restart_log.open("w") as log:
            restarted = subprocess.run(
                [sys.executable, "-m", "dimos.cli.dimos", "--domain-id", domain_a, "restart"],
                cwd=outside,
                env=base_env,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=log,
                timeout=60,
                check=False,
            )
        restart_out = restart_log.read_text()
        assert restarted.returncode == 0, restart_out
        assert f"Domain:    {domain_a}" in restart_out

        # Attach and MCP from dimos-a succeed against the restarted stack, while B stayed alive.
        bus_info_a_restarted = _worker_pid_via_bus(repo_a)
        assert bus_info_a_restarted != bus_info_a
        assert bus_info_a_restarted in _cli(["mcp", "call", "info"], cwd=repo_a).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout

        # `dimos stop` in dimos-a stops ONLY A; B remains alive and reachable.
        stop_a = _cli(["stop"], cwd=repo_a)
        assert f"Domain:    {domain_b}" in _cli(["status"], cwd=worktree_b).stdout
        assert bus_info_b in _cli(["mcp", "call", "info"], cwd=worktree_b).stdout
        assert entry_b["run_id"] not in stop_a.stdout
        all_after_stop_a = _cli(["status", "--all"], cwd=repo_a).stdout
        assert entry_b["run_id"] in all_after_stop_a
        assert f"Domain:    {domain_a}" not in all_after_stop_a

        # `dimos stop` in dimos-b stops B.
        _cli(["stop"], cwd=worktree_b)
        assert "No running DimOS instance" in _cli(["status"], cwd=worktree_b).stdout
        assert "No running DimOS instance" in _cli(["status", "--all"], cwd=worktree_b).stdout
    finally:
        sweep_leftover_daemons(state_dir)
