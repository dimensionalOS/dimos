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

"""Framed binary TCP protocol between a Live Imitation robot actor and GPU learner.

Each message is a 4-byte unsigned big-endian JSON header length, followed by the
UTF-8 JSON header and raw C-contiguous NumPy array buffers declared in
``header['_arrays']``.
"""

from __future__ import annotations

import json
import socket
import struct
from typing import Any

import numpy as np
from numpy.typing import NDArray

DEFAULT_LEARNER_PORT = 8299
MAX_HEADER_BYTES = 16 * 1024 * 1024
_LENGTH_STRUCT = struct.Struct(">I")


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    buf = bytearray(count)
    view = memoryview(buf)
    received = 0
    flags = getattr(socket, "MSG_WAITALL", 0)
    while received < count:
        n = sock.recv_into(view[received:], count - received, flags)
        if n == 0:
            raise ConnectionError("peer closed connection")
        received += n
    return bytes(buf)


def send_frame(
    sock: socket.socket,
    header: dict[str, Any],
    arrays: dict[str, NDArray[Any]] | None = None,
) -> None:
    """Send a JSON header and optional contiguous NumPy arrays in one write (avoids SSH stalls)."""
    arrays = arrays or {}
    contig = {k: np.ascontiguousarray(v) for k, v in arrays.items()}
    meta = {k: [str(v.dtype), list(v.shape)] for k, v in contig.items()}
    payload = dict(header)
    if meta:
        payload["_arrays"] = meta
    raw_header = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    parts = [_LENGTH_STRUCT.pack(len(raw_header)), raw_header]
    parts.extend(arr.tobytes() for arr in contig.values())
    sock.sendall(b"".join(parts))


def recv_frame(sock: socket.socket) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Receive one framed message, returning ``(header, arrays)``."""
    length = int(_LENGTH_STRUCT.unpack(_recv_exact(sock, _LENGTH_STRUCT.size))[0])
    if length > MAX_HEADER_BYTES:
        raise ValueError(f"wire header length {length} exceeds maximum {MAX_HEADER_BYTES}")
    header: dict[str, Any] = json.loads(_recv_exact(sock, length).decode("utf-8"))
    arrays: dict[str, NDArray[Any]] = {}
    for key, (dtype_name, shape) in header.pop("_arrays", {}).items():
        dtype = np.dtype(dtype_name)
        nbytes = int(np.prod(shape, dtype=np.int64)) * dtype.itemsize
        raw = _recv_exact(sock, nbytes)
        arrays[key] = np.frombuffer(raw, dtype=dtype).reshape(shape).copy()
    return header, arrays
