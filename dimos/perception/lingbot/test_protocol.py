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

import io
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from dimos.perception.lingbot.protocol import (
    HEADER,
    MAX_PACKET_BYTES,
    encode_packet,
    read_packet,
)
from dimos.perception.lingbot.worker import serve


def test_packet_roundtrip_and_truncated_stream():
    encoded = encode_packet({"depth": np.array([[1.0, 2.0]], dtype=np.float32)})
    packet = read_packet(io.BytesIO(encoded))
    np.testing.assert_array_equal(packet["depth"], [[1.0, 2.0]])
    with pytest.raises(EOFError, match="Truncated"):
        read_packet(io.BytesIO(encoded[:-1]))
    with pytest.raises(ValueError, match="length"):
        read_packet(io.BytesIO(HEADER.pack(MAX_PACKET_BYTES + 1)))


def test_worker_correlates_delayed_initialization_and_resets(mocker):
    first = mocker.Mock()
    first.online.side_effect = [
        None,
        None,
        {"depth": np.ones((3, 2, 2)), "depth_conf": np.full((3, 2, 2), 5.0)},
    ]
    second = mocker.Mock()
    second.online.return_value = None
    model = mocker.Mock()
    model.create_stream.side_effect = [first, second]
    requests = [
        {"input_id": np.array(i), "rgb": np.zeros((2, 2, 3), dtype=np.uint8)}
        for i in (100, 103, 105)
    ]
    requests.extend(
        [
            {"reset": np.array(True)},
            {"input_id": np.array(109), "rgb": np.zeros((2, 2, 3), dtype=np.uint8)},
        ]
    )
    output = io.BytesIO()
    mocker.patch.object(
        sys, "stdin", SimpleNamespace(buffer=io.BytesIO(b"".join(map(encode_packet, requests))))
    )
    mocker.patch.object(sys, "stdout", SimpleNamespace(buffer=output))
    serve(model)
    output.seek(0)
    assert read_packet(output)["ready"]
    assert read_packet(output)["input_ids"].size == 0
    assert read_packet(output)["input_ids"].size == 0
    np.testing.assert_array_equal(read_packet(output)["input_ids"], [100, 103, 105])
    assert read_packet(output)["reset"]
    assert read_packet(output)["input_ids"].size == 0
    first.close.assert_called_once()
    second.close.assert_called_once()
