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

"""Domain selection through the on-disk registry and fresh client processes."""

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import sys

import pytest

from dimos.core.run_registry import REGISTRY_DIR, RunEntry, cleanup_stale
from dimos.utils.testing.domain_process import (
    run_cli_with_state,
    run_domain_probe,
    run_in_workspace,
    write_run_entry,
)


def test_status_lists_live_instances_across_domains(tmp_path: Path) -> None:
    state = tmp_path / "state"
    assert "No running" in run_cli_with_state(tmp_path, state, "status", "--all")
    write_run_entry(state, "run-a", domain_id="alpha")
    write_run_entry(state, "run-b", pid=os.getppid(), domain_id="beta")
    write_run_entry(state, "run-empty", domain_id="")
    write_run_entry(state, "run-dead", domain_id="gamma", pid=2_000_000_000)
    scoped = run_cli_with_state(tmp_path, state, "--domain-id", "alpha", "status")
    assert "run-a" in scoped and "run-b" not in scoped
    for flag in ("--all", "-a"):
        all_runs = run_cli_with_state(tmp_path, state, "--domain-id", "alpha", "status", flag)
        for run_id, domain in (("run-a", "alpha"), ("run-b", "beta"), ("run-empty", "(default)")):
            assert f"Run ID:    {run_id}" in all_runs
            assert f"Domain:    {domain}" in all_runs
        assert str(os.getpid()) in all_runs and str(os.getppid()) in all_runs
        assert "run-dead" not in all_runs


def test_status_shows_legacy_zenoh_domain(tmp_path: Path) -> None:
    state = tmp_path / "state"
    write_run_entry(state, "legacy-run", config_overrides={"zenoh_domain": "robot-a"})

    scoped = run_cli_with_state(tmp_path, state, "--domain-id", "robot-a", "status")
    assert "legacy-run" in scoped
    assert "Domain:    robot-a" in scoped
    assert "Domain:    robot-a" in run_cli_with_state(tmp_path, state, "status", "--all")
    other = run_cli_with_state(tmp_path, state, "--domain-id", "robot-b", "status")
    assert "domain 'robot-a'" in other


def _scan_while_entry_disappears(operation: str) -> None:
    keep = RunEntry(
        run_id="keep", pid=os.getpid(), blueprint="test", started_at="now", log_dir="logs"
    )
    keep.save()
    gate = REGISTRY_DIR / "first.json"
    twin = REGISTRY_DIR / "second.json"
    os.mkfifo(gate)
    os.link(gate, twin)

    def remove_after_scan() -> None:
        # Both names open the same pipe. The first read blocks after the directory was enumerated.
        with gate.open("w") as writer:
            gate.unlink()
            twin.unlink()
            writer.write(keep.registry_path.read_text())

    with ThreadPoolExecutor(max_workers=1) as pool:
        removed = pool.submit(remove_after_scan)
        if operation == "status":
            result = run_in_workspace(
                [sys.executable, "-m", "dimos.cli.dimos", "status", "--all"], cwd=Path.cwd()
            )
            assert result.returncode == 0, result.stdout
            assert "Run ID:    keep" in result.stdout
        else:
            assert cleanup_stale() == 0
        removed.result(timeout=10)
    assert keep.registry_path.is_file()


@pytest.mark.parametrize("operation", ["status", "cleanup"])
def test_registry_survives_entry_disappearing_mid_scan(tmp_path: Path, operation: str) -> None:
    run_domain_probe(_scan_while_entry_disappears, operation, cwd=tmp_path)
