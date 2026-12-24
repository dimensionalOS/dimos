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

import pytest

from dimos.protocol.pubsub.benchmarks.cases import Case, cases, memory_msggen, memory_pubsub_channel
from dimos.protocol.pubsub.benchmarks.throughput import measure
from dimos.protocol.pubsub.impl.memory import Memory


@pytest.mark.parametrize("drop_messages", [False, True])
def test_measure_counts_delivery_and_loss(drop_messages, mocker):
    if drop_messages:
        mocker.patch.object(Memory, "publish")
    result = measure(
        Case(memory_pubsub_channel, memory_msggen),
        msg_size=64,
        max_messages=5,
        receive_timeout=0,
    )

    assert result.msgs_sent == 5
    assert result.msgs_received == (0 if drop_messages else 5)
    assert result.loss_pct == (100 if drop_messages else 0)


@pytest.mark.parametrize(
    "case",
    [
        Case(memory_pubsub_channel, memory_msggen),
        *(candidate for candidate in cases if candidate.name == "webrtc_loopback"),
    ],
    ids=lambda case: case.name,
)
def test_unsubscribe_during_local_delivery(case: Case[str, bytes]) -> None:
    with case.pubsub_context() as bus:
        continuous: list[bytes] = []
        replaced: list[bytes] = []

        def receiver(message: bytes, topic: str) -> None:
            replaced.append(message)

        def one_shot(message: bytes, topic: str) -> None:
            stop()
            cancel()
            bus.subscribe(topic, receiver)

        stop = bus.subscribe("topic", one_shot)
        bus.subscribe("topic", lambda msg, _: continuous.append(msg))
        cancel = bus.subscribe("topic", receiver)
        bus.publish("topic", b"a")
        cancel()  # The original handle cannot cancel the replacement.
        bus.publish("topic", b"b")

        assert continuous == [b"a", b"b"]
        assert replaced == [b"b"]
