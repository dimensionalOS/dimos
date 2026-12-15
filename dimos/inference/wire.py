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

"""Framed binary TCP protocol for low-latency robot-to-GPU policy serving and online learning.

Each message is a 4-byte unsigned big-endian JSON header length, followed by the
UTF-8 JSON header and raw C-contiguous NumPy array buffers declared in
``header['_arrays']``.
"""

from __future__ import annotations

import json
import socket
import struct
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray

DEFAULT_LEARNER_PORT = 8299
MAX_HEADER_BYTES = 16 * 1024 * 1024
MAX_HELLO_HEADER_BYTES = 16 * 1024
MAX_ARRAY_BYTES = 256 * 1024 * 1024
MAX_EPISODE_BYTES = 2 * 1024 * 1024 * 1024
_READ_CHUNK_BYTES = 1024 * 1024
_LENGTH_STRUCT = struct.Struct(">I")


def _apply_deadline(sock: socket.socket, deadline: float | None) -> None:
    if deadline is None:
        return
    remaining = deadline - time.monotonic()
    if remaining <= 0.0:
        raise TimeoutError("wire read deadline exceeded")
    sock.settimeout(remaining)


def _recv_exact(sock: socket.socket, count: int, deadline: float | None = None) -> bytes:
    if count == 0:
        return b""
    if count <= _READ_CHUNK_BYTES:
        buf = bytearray(count)
        view = memoryview(buf)
        received = 0
        while received < count:
            _apply_deadline(sock, deadline)
            n_read = sock.recv_into(view[received:], count - received)
            if n_read == 0:
                raise ConnectionError("peer closed connection")
            received += n_read
        return bytes(buf)

    chunks: list[bytes] = []
    remaining = count
    while remaining > 0:
        _apply_deadline(sock, deadline)
        chunk = sock.recv(min(_READ_CHUNK_BYTES, remaining))
        if not chunk:
            raise ConnectionError("peer closed connection")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def send_frame(
    sock: socket.socket,
    header: dict[str, Any],
    arrays: dict[str, NDArray[Any]] | None = None,
) -> None:
    """Send a JSON header and optional contiguous NumPy arrays in one write."""
    arrays = arrays or {}
    contig = {key: np.ascontiguousarray(arr) for key, arr in arrays.items()}
    meta = {key: [str(arr.dtype), list(arr.shape)] for key, arr in contig.items()}
    payload = dict(header)
    if meta:
        payload["_arrays"] = meta
    raw_header = json.dumps(payload, separators=(",", ":")).encode("utf-8")
    parts = [_LENGTH_STRUCT.pack(len(raw_header)), raw_header]
    parts.extend(arr.tobytes() for arr in contig.values())
    sock.sendall(b"".join(parts))


def recv_frame(
    sock: socket.socket,
    *,
    max_header_bytes: int | None = None,
    max_array_bytes: int | None = None,
    allow_arrays: bool = True,
    deadline: float | None = None,
) -> tuple[dict[str, Any], dict[str, NDArray[Any]]]:
    """Receive one framed message, returning ``(header, arrays)``."""
    header_limit = MAX_HEADER_BYTES if max_header_bytes is None else max_header_bytes
    array_limit = MAX_ARRAY_BYTES if max_array_bytes is None else max_array_bytes
    prev_timeout: float | None = None
    if deadline is not None:
        prev_timeout = sock.gettimeout()
    try:
        length = int(
            _LENGTH_STRUCT.unpack(_recv_exact(sock, _LENGTH_STRUCT.size, deadline=deadline))[0]
        )
        if length == 0 or length > header_limit:
            raise ValueError(f"wire header length {length} outside (0, {header_limit}]")
        header = json.loads(_recv_exact(sock, length, deadline=deadline).decode("utf-8"))
        if not isinstance(header, dict):
            raise ValueError("wire header must be a JSON object")
        raw_arrays = header.pop("_arrays", {})
        if raw_arrays and not allow_arrays:
            raise ValueError("arrays are not permitted in this wire frame")
        if not isinstance(raw_arrays, dict):
            raise ValueError("wire _arrays metadata must be a JSON object")

        array_specs: list[tuple[str, np.dtype[Any], tuple[int, ...], int]] = []
        total_array_bytes = 0
        for key, spec in raw_arrays.items():
            if not isinstance(spec, list) or len(spec) != 2:
                raise ValueError(f"invalid array metadata for {key!r}")
            dtype_name, raw_shape = spec
            if not isinstance(raw_shape, list):
                raise ValueError(f"invalid array shape for {key!r}")
            shape = tuple(int(dim) for dim in raw_shape)
            if any(dim < 0 for dim in shape):
                raise ValueError(f"negative dimension in shape {shape} for {key!r}")
            dtype = np.dtype(dtype_name)
            num_elements = 1
            for dim in shape:
                num_elements *= dim
                if num_elements * dtype.itemsize > array_limit:
                    raise ValueError(
                        f"wire array {key!r} exceeds maximum payload size {array_limit}"
                    )
            nbytes = num_elements * dtype.itemsize
            total_array_bytes += nbytes
            if total_array_bytes > array_limit:
                raise ValueError(
                    f"total wire array bytes {total_array_bytes} exceeds maximum {array_limit}"
                )
            array_specs.append((str(key), dtype, shape, nbytes))

        arrays: dict[str, NDArray[Any]] = {}
        for key, dtype, shape, nbytes in array_specs:
            raw = _recv_exact(sock, nbytes, deadline=deadline)
            arrays[key] = np.frombuffer(raw, dtype=dtype).reshape(shape).copy()
        return header, arrays
    finally:
        if deadline is not None:
            try:
                sock.settimeout(prev_timeout)
            except OSError:
                pass


def measure_wire_rtt_ms(
    sock: socket.socket,
    payload_bytes: int = 96 * 1024,
    samples: int = 3,
) -> float:
    """Measure realistic upload-weighted TCP round-trip time (ms) using ``ping`` frames.

    Sends one warm-up frame plus ``samples`` timed frames carrying ``payload_bytes`` of
    dummy uint8 bytes (matching a real camera-observation query) and returns the 80th
    percentile latency in milliseconds.
    """
    dummy = np.zeros(max(1, int(payload_bytes)), dtype=np.uint8)
    times_ms: list[float] = []
    for sample_idx in range(max(1, samples) + 1):
        t0 = time.perf_counter()
        send_frame(sock, {"op": "ping", "ts": t0}, {"payload": dummy})
        recv_frame(sock)
        if sample_idx > 0:
            times_ms.append((time.perf_counter() - t0) * 1000.0)
    return float(np.percentile(times_ms, 80))
