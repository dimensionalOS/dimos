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

from collections.abc import Callable
from dataclasses import dataclass
import threading
from typing import Any

from dimos.protocol.encode import encoder as encode
from dimos.protocol.pubsub.encoders import PubSubEncoderMixin
from dimos.protocol.pubsub.spec import PubSub


@dataclass(slots=True)
class _Registration:
    callback: Callable[[Any, str], None]
    active: bool = True


class Memory(PubSub[str, Any]):
    def __init__(self) -> None:
        self._map: dict[str, tuple[_Registration, ...]] = {}
        self._lock = threading.Lock()

    def publish(self, topic: str, message: Any) -> None:
        # Only subscription changes copy the tuple. A callback can cancel a later
        # registration in this snapshot, but replacements start on the next publish.
        for registration in self._map.get(topic, ()):
            if registration.active:
                registration.callback(message, topic)

    def subscribe(self, topic: str, callback: Callable[[Any, str], None]) -> Callable[[], None]:
        registration = _Registration(callback)
        with self._lock:
            self._map[topic] = (*self._map.get(topic, ()), registration)
        return lambda: self._remove(topic, registration)

    def _remove(self, topic: str, registration: _Registration) -> None:
        with self._lock:
            if not registration.active:
                return
            registration.active = False
            remaining = tuple(r for r in self._map[topic] if r is not registration)
            if remaining:
                self._map[topic] = remaining
            else:
                del self._map[topic]

    def unsubscribe(self, topic: str, callback: Callable[[Any, str], None]) -> None:
        for registration in self._map.get(topic, ()):
            if registration.callback == callback:
                self._remove(topic, registration)
                return


class MemoryWithJSONEncoder(PubSubEncoderMixin, Memory):  # type: ignore[type-arg]
    """Memory PubSub with JSON encoding/decoding."""

    def encode(self, msg: Any, topic: str) -> bytes:
        return encode.JSON.encode(msg)

    def decode(self, msg: bytes, topic: str) -> Any:
        return encode.JSON.decode(msg)
