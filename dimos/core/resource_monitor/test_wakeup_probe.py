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

from types import SimpleNamespace

import pytest

from dimos.core.resource_monitor import wakeup_probe


def test_probe_publishes_actual_delays_and_expires_old_samples(monkeypatch, mocker) -> None:
    now = 100.0
    out = mocker.MagicMock()

    def sleep(delay: float) -> None:
        nonlocal now
        if now >= 107:
            raise StopIteration
        now += delay + (0.25 if now == 100.0 else 0.002)

    monkeypatch.setattr(wakeup_probe, "time", SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    with pytest.raises(StopIteration):
        wakeup_probe.measure_wakeups(out)

    reports = [call.args[1] for call in out.__setitem__.call_args_list]
    assert reports[0][1:] == pytest.approx((250.0, 250.0))
    assert reports[-1][0] >= 106
    assert reports[-1][1:] == pytest.approx((2.0, 2.0))
