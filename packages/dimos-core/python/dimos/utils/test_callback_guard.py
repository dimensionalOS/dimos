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

from types import SimpleNamespace
from typing import Any

import pytest

from dimos.utils import callback_guard
from dimos.utils.callback_guard import (
    CALLBACK_RAISED,
    REPORT_PERIOD_S,
    CallbackCounts,
    CallbackGuard,
)


@pytest.fixture
def records(monkeypatch: pytest.MonkeyPatch) -> list[dict[str, Any]]:
    logged: list[dict[str, Any]] = []
    logger = SimpleNamespace(
        error=lambda event, **fields: logged.append({"event": event, **fields})
    )
    monkeypatch.setattr(callback_guard, "logger", logger)
    return logged


def _raise(value: int) -> None:
    raise ValueError(f"No {value}")


def test_failures_after_the_first_are_summed_up(
    monkeypatch: pytest.MonkeyPatch, records: list[dict[str, Any]]
) -> None:
    now = 100.0
    monkeypatch.setattr(callback_guard, "time", SimpleNamespace(monotonic=lambda: now))
    counts = CallbackCounts()
    guard = CallbackGuard(counts, stream="tick")
    received: list[int] = []

    for value in range(3):
        guard.call(_raise, value)
    now += REPORT_PERIOD_S
    guard.call(_raise, 3)
    guard.call(_raise, 4)
    guard.call(received.append, 5)

    record = {"event": CALLBACK_RAISED, "stream": "tick", "exc_info": True}
    assert records == [record | {"failures": 1}, record | {"failures": 3}]
    assert received == [5]
    assert (counts.calls, counts.failures) == (6, 5)


def test_each_subscription_logs_its_first_failure(records: list[dict[str, Any]]) -> None:
    counts = CallbackCounts()
    first = CallbackGuard(counts, callback="first")
    second = CallbackGuard(counts, callback="second")

    for value in range(2):
        first.call(_raise, value)
        second.call(_raise, value)

    assert [(record["callback"], record["failures"]) for record in records] == [
        ("first", 1),
        ("second", 1),
    ]
    assert (counts.calls, counts.failures) == (4, 4)
