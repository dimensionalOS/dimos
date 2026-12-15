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

"""A live simulator driven through ``dimos run``."""

from __future__ import annotations

from collections.abc import Callable, Sequence
import time
from typing import TYPE_CHECKING

from dimos.evals.environments.live import LiveEnvironment, LiveEnvironmentConfig

if TYPE_CHECKING:
    from dimos.memory.store.base import Store

# A stream whose last sample is older than this (s) is not being published now.
FRESH_S = 10.0


class SimConfig(LiveEnvironmentConfig):
    pass


class Sim(LiveEnvironment):
    """A live simulator; subclasses add its ``--simulation`` flags and scene setup."""

    config: SimConfig

    def wait_for_fresh_streams(
        self,
        recording: Store,
        streams: Sequence[str],
        *,
        deadline: float,
        check: Callable[[], None] | None = None,
    ) -> bool:
        """Wait for a fresh sample on each of ``streams``; False if ``deadline`` came first.

        ``check`` runs before each read: a ``LookupError`` from it means "not ready yet",
        any other error ends the wait.
        """
        # Message timestamps are Unix wall-clock seconds; the deadline is monotonic.
        while time.monotonic() < deadline:
            try:
                if check is not None:
                    check()
                ages = [
                    time.time() - getattr(recording.streams, name).last().data.ts
                    for name in streams
                    if name in recording.streams
                ]
            except (LookupError, AttributeError):
                ages = []
            if len(ages) == len(streams) and all(age < FRESH_S for age in ages):
                return True
            time.sleep(0.1)
        return False
