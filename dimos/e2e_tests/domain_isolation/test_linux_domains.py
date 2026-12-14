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

from __future__ import annotations

from collections.abc import Callable
import json
from pathlib import Path
import sys
from uuid import uuid4

from coverage import Coverage
import pytest

from dimos.constants import LOG_DIR
from dimos.e2e_tests.domain_isolation.domain_lab import CLI, PYTHON, DomainLab
from dimos.utils.testing.domain_process import run_in_workspace

pytestmark = [
    pytest.mark.self_hosted_large,
    pytest.mark.skipif(sys.platform != "linux", reason="requires Linux namespaces"),
]


def _sandbox(logs: Path, cleanup: Callable[[Callable[[], None]], None]) -> list[str]:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    args = [
        "bwrap",
        "--ro-bind",
        "/",
        "/",
        "--bind",
        "/tmp",
        "/tmp",
        "--bind",
        str(logs),
        str(LOG_DIR),
        "--dev",
        "/dev",
        "--proc",
        "/proc",
    ]
    # The checkout is read-only here. Collect child data through the writable log mount.
    if (cov := Coverage.current()) is not None:
        args.extend(["--setenv", "COVERAGE_FILE", str(LOG_DIR / Path(cov.config.data_file).name)])
        cleanup(lambda: cov.combine([str(logs)]))
    return args


class MachineTests(DomainLab):
    def test_same_directory_distinct_machine_ids_and_explicit_cross_talk(self) -> None:
        machines = []
        logs = self.root / "run-logs"
        logs.mkdir()
        sandbox = _sandbox(logs, self.addClassCleanup)
        for idx in range(2):
            machine_id = self.root / f"machine-id-{idx}"
            machine_id.write_text(uuid4().hex + "\n")
            prefix = [
                *sandbox,
                "--unshare-uts",
                "--hostname",
                "same-name",
                "--ro-bind",
                str(machine_id),
                "/etc/machine-id",
            ]
            dbus_id = Path("/var/lib/dbus/machine-id")
            if dbus_id.is_file() and not dbus_id.samefile("/etc/machine-id"):
                prefix += ["--ro-bind", str(machine_id), "/var/lib/dbus/machine-id"]
            machines.append([*prefix, "--"])
        domains = [self.config(self.alpha, prefix=p)["domain_id"] for p in machines]
        self.assertNotEqual(*domains)
        first = self.stack("alpha", self.alpha, prefix=machines[0])
        self.ready(first, "inspect", cwd=self.alpha, prefix=machines[0])
        second = self.stack("beta", self.alpha, prefix=machines[1])
        self.ready(second, "inspect", cwd=self.alpha, prefix=machines[1])
        for prefix, marker in zip(machines, ("alpha", "beta"), strict=True):
            self.assertEqual(self.client("inspect", cwd=self.alpha, prefix=prefix)["robot"], marker)
        self.assertEqual(
            self.client(
                "inspect", cwd=self.beta, prefix=machines[1], env={"DIMOS_DOMAIN_ID": domains[0]}
            )["robot"],
            "alpha",
        )


class LogTests(DomainLab):
    def test_missing_domain_cannot_read_another_live_runs_log(self) -> None:
        logs = self.root / "logs"
        stopped = logs / "00000000-stopped"
        stopped.mkdir(parents=True)
        marker = "entry from a stopped run"
        (stopped / "main.jsonl").write_text(json.dumps({"event": marker}) + "\n")
        prefix = _sandbox(logs, self.addClassCleanup)
        server = self.stack("alpha", self.alpha, prefix=prefix)
        self.ready(server, "inspect", cwd=self.alpha)
        own = self.execute([*prefix, CLI, "log", "-n", "1"], cwd=self.alpha)
        self.assertTrue(own.stdout.strip())
        self.assertNotIn(marker, own.stdout)
        missing = self.execute(
            [*prefix, CLI, "--domain-id", "missing", "log"], cwd=self.beta, check=False
        )
        self.assertEqual(missing.returncode, 1)
        self.assertIn("No log files found", missing.stdout)
        implicit = self.execute([*prefix, CLI, "log"], cwd=self.beta)
        self.assertIn(marker, implicit.stdout)


def test_agent_load_records_own_endpoint_when_sibling_holds_default_port(
    tmp_path: Path, request: pytest.FixtureRequest
) -> None:
    logs = tmp_path / "logs"
    logs.mkdir()
    result = run_in_workspace(
        [
            *_sandbox(logs, request.addfinalizer),
            "--unshare-net",
            "--unshare-pid",
            "--die-with-parent",
            "--",
            PYTHON,
            "-m",
            "unittest",
            "dimos.e2e_tests.domain_isolation.harness_fixture.AgentEndpointTests",
        ],
        cwd=tmp_path,
        timeout=150,
    )
    assert result.returncode == 0, result.stdout
