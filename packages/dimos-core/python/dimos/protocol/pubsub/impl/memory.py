# Copyright 2025-2026 Dimensional Inc.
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

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
import sys
import threading
from typing import Any

from dimos.protocol.encode import encoder as encode
from dimos.protocol.pubsub.encoders import PubSubEncoderMixin
from dimos.protocol.pubsub.spec import PubSub

if sys.version_info >= (3, 13):
    _QUEUE_ERRORS = (asyncio.QueueFull, asyncio.QueueShutDown)
else:
    _QUEUE_ERRORS = (asyncio.QueueFull,)


@dataclass(slots=True)
class _Registration:
    callback: Callable[[Any, str], None] | None


class Memory(PubSub[str, Any]):
    def __init__(self) -> None:
        self._map: dict[str, tuple[_Registration, ...]] = {}
        self._lock = threading.RLock()

    def publish(self, topic: str, message: Any) -> None:
        # Only subscription changes copy the tuple. A callback can cancel a later
        # registration in this snapshot, but replacements start on the next publish.
        rejected: Exception | None = None
        try:
            for registration in self._map.get(topic, ()):
                callback = registration.callback
                if callback is not None:
                    try:
                        callback(message, topic)
                    except _QUEUE_ERRORS as error:
                        # Report the first rejection after giving every live receiver a turn.
                        if rejected is None:
                            # Don't keep the retiring listener alive via its traceback.
                            rejected = error.with_traceback(None)
                    finally:
                        # Its finalizer may cancel the very next registration.
                        del callback
            if rejected is not None:
                raise rejected
        finally:
            # The rejection's traceback points back to this frame and its message.
            del rejected

    def subscribe(self, topic: str, callback: Callable[[Any, str], None]) -> Callable[[], None]:
        registration = _Registration(callback)
        self._update_registrations(topic, registration, remove=False)

        def unsubscribe() -> None:
            self._update_registrations(topic, registration, remove=True)

        return unsubscribe

    def _update_registrations(
        self, topic: str, registration: _Registration, *, remove: bool
    ) -> bool:
        if remove:
            if registration.callback is None:
                return False
            registration.callback = None

        # A finalizer may unsubscribe while a snapshot is being installed.
        # Never wait to prune a cleared slot. The next update also prunes it.
        while True:
            previous = self._map.get(topic)
            updated = tuple(entry for entry in previous or () if entry.callback is not None)
            if not remove:
                updated += (registration,)
            if not self._lock.acquire(blocking=not remove):
                return True
            try:
                if self._map.get(topic) is not previous:
                    if remove:
                        return True
                    continue
                if updated:
                    self._map[topic] = updated
                else:
                    self._map.pop(topic, None)
                return True
            finally:
                self._lock.release()

    def unsubscribe(self, topic: str, callback: Callable[[Any, str], None]) -> None:
        try:
            for registration in self._map.get(topic, ()):
                registered = registration.callback
                try:
                    if registered is None:
                        continue
                    if registered is callback or registered == callback:
                        # Equality can itself remove this match.
                        if self._update_registrations(topic, registration, remove=True):
                            return
                finally:
                    del registered
        except (KeyError, ValueError):
            # Keep removal a no-op when callback equality is ambiguous (e.g. arrays).
            return


class MemoryWithJSONEncoder(PubSubEncoderMixin, Memory):  # type: ignore[type-arg]
    """Memory PubSub with JSON encoding/decoding."""

    def encode(self, msg: Any, topic: str) -> bytes:
        return encode.JSON.encode(msg)

    def decode(self, msg: bytes, topic: str) -> Any:
        return encode.JSON.decode(msg)
