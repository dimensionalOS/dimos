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

"""Count the callbacks that raise, and log them at a limited rate."""

import threading
import time
from typing import Any

from dimos.utils.logging_config import setup_logger

logger = setup_logger()

CALLBACK_RAISED = "Callback raised"

# After its first record, a guard writes at most one record in this many seconds.
REPORT_PERIOD_S = 5.0


class CallbackGuard:
    """Counts the calls and the failures of callbacks, and logs the failures at a limited rate.

    A stream has one for all its subscribers. `calls` and `failures` are totals, for a
    reader outside the code that calls the callbacks. The failures after the last record
    are only in `failures`.
    """

    def __init__(self) -> None:
        self.calls = 0
        self.failures = 0
        self._lock = threading.Lock()
        self._unreported = 0
        self._next_report = 0.0

    def count_call(self) -> None:
        with self._lock:
            self.calls += 1

    def failed(self, **fields: Any) -> None:
        """Count the exception that is being handled, and log it unless a record is too recent.

        A record has the traceback of its own failure, and in `failures` the number of
        failures since the record before it.
        """
        now = time.monotonic()
        with self._lock:
            self.failures += 1
            self._unreported += 1
            if now < self._next_report:
                return
            self._next_report = now + REPORT_PERIOD_S
            failures, self._unreported = self._unreported, 0
        logger.error(CALLBACK_RAISED, **fields, failures=failures, exc_info=True)
