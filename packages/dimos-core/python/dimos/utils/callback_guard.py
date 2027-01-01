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

"""Call callbacks, count the ones that raise, and log them at a limited rate."""

from collections.abc import Callable
import threading
import time
from typing import Any, TypeVar

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

T = TypeVar("T")

CALLBACK_RAISED = "Callback raised"

# After its first record, a subscription writes at most one record in this many seconds.
REPORT_PERIOD_S = 5.0


class CallbackCounts:
    """How often the subscribers of one stream were called, and how often they raised.

    Totals, for a reader outside the code that calls the subscribers.
    """

    def __init__(self) -> None:
        self.calls = 0
        self.failures = 0
        self._lock = threading.Lock()

    def count_call(self) -> None:
        with self._lock:
            self.calls += 1

    def count_failure(self) -> None:
        with self._lock:
            self.failures += 1


class CallbackGuard:
    """Calls the callbacks of one subscription, and logs the ones that raise.

    The first failure is logged, and after it one failure in REPORT_PERIOD_S. A record has
    the traceback of its own failure, and in `failures` the number of failures since the
    record before it. The failures after the last record are only in the counts.
    """

    def __init__(self, counts: CallbackCounts | None = None, **fields: Any) -> None:
        self._counts = counts or CallbackCounts()
        self._fields = fields
        self._lock = threading.Lock()
        self._unreported = 0
        self._next_report = 0.0

    def call(self, callback: Callable[[T], Any], value: T) -> None:
        """Call `callback`. What it raises is logged, and does not reach the caller."""
        self._counts.count_call()
        try:
            callback(value)
        except Exception:
            self._counts.count_failure()
            self._report()

    def _report(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._unreported += 1
            if now < self._next_report:
                return
            self._next_report = now + REPORT_PERIOD_S
            failures, self._unreported = self._unreported, 0
        logger.error(CALLBACK_RAISED, **self._fields, failures=failures, exc_info=True)
