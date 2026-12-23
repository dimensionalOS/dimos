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
from typing import Any

import pytest

from dimos.utils import callback_guard
from dimos.utils.callback_guard import CALLBACK_RAISED, REPORT_PERIOD_S, CallbackGuard


def _fail(guard: CallbackGuard) -> None:
    try:
        raise ValueError("No")
    except ValueError:
        guard.failed(stream="tick")


def test_failures_after_the_first_are_summed_up(monkeypatch: pytest.MonkeyPatch) -> None:
    records: list[dict[str, Any]] = []
    logger = SimpleNamespace(
        error=lambda event, **fields: records.append({"event": event, **fields})
    )
    monkeypatch.setattr(callback_guard, "logger", logger)
    now = 100.0
    monkeypatch.setattr(callback_guard, "time", SimpleNamespace(monotonic=lambda: now))
    guard = CallbackGuard()

    for _ in range(3):
        _fail(guard)
    now += REPORT_PERIOD_S
    _fail(guard)
    _fail(guard)

    record = {"event": CALLBACK_RAISED, "stream": "tick", "exc_info": True}
    assert records == [record | {"failures": 1}, record | {"failures": 3}]
    assert guard.failures == 5
