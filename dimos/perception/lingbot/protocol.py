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

"""Bounded, pickle-free array packets for the optional LingBot subprocess."""

from __future__ import annotations

import asyncio
import io
import struct
from typing import Any, BinaryIO

import numpy as np
from numpy.typing import NDArray

MAX_PACKET_BYTES = 64 * 1024 * 1024
HEADER = struct.Struct("!Q")
Packet = dict[str, NDArray[Any]]


def encode_packet(values: Packet) -> bytes:
    buffer = io.BytesIO()
    arrays: dict[str, Any] = dict(values)
    np.savez(buffer, **arrays)
    payload = buffer.getvalue()
    if len(payload) > MAX_PACKET_BYTES:
        raise ValueError("LingBot packet exceeds size limit")
    return HEADER.pack(len(payload)) + payload


def decode_packet(payload: bytes) -> Packet:
    with np.load(io.BytesIO(payload), allow_pickle=False) as arrays:
        return {key: arrays[key] for key in arrays.files}


def packet_size(header: bytes) -> int:
    size = int(HEADER.unpack(header)[0])
    if not 0 < size <= MAX_PACKET_BYTES:
        raise ValueError(f"Invalid LingBot packet length: {size}")
    return size


def read_packet(stream: BinaryIO) -> Packet | None:
    header = stream.read(HEADER.size)
    if not header:
        return None
    if len(header) != HEADER.size:
        raise EOFError("Truncated LingBot packet header")
    size = packet_size(header)
    chunks = bytearray()
    while len(chunks) < size:
        chunk = stream.read(size - len(chunks))
        if not chunk:
            raise EOFError("Truncated LingBot packet")
        chunks.extend(chunk)
    return decode_packet(bytes(chunks))


async def read_packet_async(stream: asyncio.StreamReader) -> Packet:
    size = packet_size(await stream.readexactly(HEADER.size))
    return decode_packet(await stream.readexactly(size))
