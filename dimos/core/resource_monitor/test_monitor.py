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

import os
from types import SimpleNamespace

from structlog.testing import capture_logs

from dimos.core.resource_monitor import monitor as monitor_module
from dimos.core.resource_monitor.logger import ResourceLogger
from dimos.core.resource_monitor.monitor import StatsMonitor
from dimos.core.resource_monitor.wakeup_probe import WakeupStats


def test_monitor_reports_age_and_warns_once_per_stall(monkeypatch, mocker) -> None:
    now = 100.0
    monkeypatch.setattr(monitor_module, "time", SimpleNamespace(monotonic=lambda: now))
    worker = SimpleNamespace(
        worker_id=0,
        pid=os.getpid(),
        dedicated=False,
        module_names=["Planner"],
        cpu_requested=0.4,
        wakeup_stats=WakeupStats(99.0, 5.0, 25.0),
    )
    dead = SimpleNamespace(
        worker_id=1, pid=None, dedicated=False, module_names=[], cpu_requested=0.0
    )
    captured = mocker.Mock(spec=ResourceLogger)
    monitor = StatsMonitor(SimpleNamespace(workers=[worker, dead]), resource_logger=captured)

    monitor._collect_and_log()
    alive, missing = captured.log_stats.call_args.args[1]
    assert alive.cpu_requested == 0.4
    assert (alive.wakeup_p99_ms, alive.wakeup_max_ms, alive.probe_age_s) == (5.0, 25.0, 1.0)
    assert (missing.alive, missing.probe_age_s) == (False, None)

    with capture_logs() as logs:
        now += 11
        monitor._collect_and_log()
        assert captured.log_stats.call_args.args[1][0].probe_age_s == 12.0
        monitor._collect_and_log()
        worker.wakeup_stats = WakeupStats(now, 0.2, 1.0)
        monitor._collect_and_log()
        now += 13
        monitor._collect_and_log()
    assert [(entry["worker_id"], entry["probe_age_s"]) for entry in logs] == [(0, 12.0), (0, 13.0)]
