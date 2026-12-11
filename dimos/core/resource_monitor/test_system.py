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

import subprocess
from types import SimpleNamespace

from dimos.core.resource_monitor.system import SystemSampler, counter_rate, gpu_sample


def test_counter_initial_and_reset_are_unknown() -> None:
    assert counter_rate(SimpleNamespace(n=12), None, 1, "n") is None
    assert counter_rate(SimpleNamespace(n=2), SimpleNamespace(n=12), 1, "n") is None
    assert counter_rate(SimpleNamespace(n=12), SimpleNamespace(n=2), 2, "n") == 5


def test_gpu_deadline_is_reported_as_unavailable(monkeypatch) -> None:
    monkeypatch.setattr("dimos.core.resource_monitor.system.platform.system", lambda: "Darwin")

    def timeout(*args, **kwargs):
        assert kwargs["timeout"] == 0.5
        raise subprocess.TimeoutExpired("ioreg", 0.5)

    monkeypatch.setattr("dimos.core.resource_monitor.system.subprocess.run", timeout)
    sample = gpu_sample()
    assert not sample["available"]
    assert "TimeoutExpired" in sample["reason"]


def test_host_gpu_sampling_is_cached_and_cpu_first_read_is_unknown(monkeypatch) -> None:
    calls = []
    monkeypatch.setattr(
        "dimos.core.resource_monitor.system.gpu_sample",
        lambda: calls.append(1) or {"available": False},
    )
    sampler = SystemSampler()
    first = sampler.sample()
    second = sampler.sample()
    assert len(calls) == 1
    assert first["cpu_percent"] is None
    assert second["cpu_percent"] is not None
    assert len(second["cpu_per_core"]) == second["cpu_count"]
    assert first["network"][0]["rx_bytes_sec"] is None
