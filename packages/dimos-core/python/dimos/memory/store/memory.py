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

from typing import Any

from dimos.memory.backend import Backend
from dimos.memory.observationstore.memory import ListObservationStore
from dimos.memory.store.base import Store, StoreConfig
from dimos.memory.type.timing import (
    RECEPTION_TS_TAG,
    RecordingTiming,
    StreamTiming,
    largest_gap,
)


class MemoryStoreConfig(StoreConfig):
    max_size: int | None = None


class MemoryStore(Store):
    """In-memory store for experimentation.

    ``max_size`` controls how many observations each stream retains:
    - ``None`` (default) — keep all (unbounded).
    - ``N`` — rolling window of the most recent N observations.
    - ``0`` — discard immediately (live-only, no history).
    """

    config: MemoryStoreConfig

    def _create_backend(
        self, name: str, payload_type: type[Any] | None = None, **config: Any
    ) -> Backend[Any]:
        if "observation_store" not in config and self.config.observation_store is None:
            obs: ListObservationStore[Any] = ListObservationStore(
                name=name, max_size=self.config.max_size
            )
            config["observation_store"] = obs
        return super()._create_backend(name, payload_type, **config)

    def pose_counts(self) -> dict[str, int]:
        return {
            name: sum(obs.pose_tuple is not None for obs in stream)
            for name, stream in self.streams.items()
        }

    def raw_schemas(self) -> dict[str, str | None]:
        return {}

    def timing(self) -> RecordingTiming:
        streams = {}
        for name, stream in self.streams.items():
            observations = list(stream)
            received = [
                obs.tags[RECEPTION_TS_TAG] for obs in observations if RECEPTION_TS_TAG in obs.tags
            ]
            complete = received and len(received) == len(observations)
            streams[name] = StreamTiming(
                largest_gap=largest_gap(sorted(obs.ts for obs in observations)),
                span=(min(received), max(received)) if complete else None,
            )
        return RecordingTiming(streams=streams, recorder_drops=None)
