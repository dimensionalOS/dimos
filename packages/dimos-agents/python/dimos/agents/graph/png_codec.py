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

"""Minimal PNG read/write for optional ScanNet replay.

ScanNet color frames are 8-bit RGB and depth frames are 16-bit grayscale.
This codec covers those non-interlaced files without adding OpenCV to
``dimos-agents``.
"""

from __future__ import annotations

import struct
import zlib

import numpy as np
from numpy.typing import NDArray

_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def decode_png(data: bytes, name: str = "png") -> NDArray[np.uint8] | NDArray[np.uint16]:
    """Decode an 8-bit RGB/RGBA or 8/16-bit grayscale PNG."""
    if not data.startswith(_SIGNATURE):
        raise ValueError(f"could not decode {name}")
    offset = 8
    width = height = bit_depth = color_type = interlace = None
    compressed = bytearray()
    while offset + 8 <= len(data):
        length = struct.unpack(">I", data[offset : offset + 4])[0]
        kind = data[offset + 4 : offset + 8]
        start = offset + 8
        end = start + length
        if end + 4 > len(data):
            raise ValueError(f"could not decode {name}")
        chunk = data[start:end]
        offset = end + 4
        if kind == b"IHDR":
            width, height, bit_depth, color_type, _comp, _filt, interlace = struct.unpack(
                ">IIBBBBB", chunk
            )
        elif kind == b"IDAT":
            compressed.extend(chunk)
        elif kind == b"IEND":
            break
    if width is None or height is None or bit_depth is None or color_type is None:
        raise ValueError(f"could not decode {name}")
    if interlace:
        raise ValueError(f"interlaced PNG is unsupported: {name}")
    raw = zlib.decompress(bytes(compressed))
    channels = {0: 1, 2: 3, 6: 4}.get(color_type)
    if channels is None or bit_depth not in {8, 16}:
        raise ValueError(f"unsupported PNG format in {name}")
    if color_type != 0 and bit_depth != 8:
        raise ValueError(f"unsupported PNG format in {name}")
    sample_bytes = bit_depth // 8
    stride = width * channels * sample_bytes
    expected = height * (1 + stride)
    if len(raw) < expected:
        raise ValueError(f"could not decode {name}")
    rows = _unfilter(raw, height, stride, channels * sample_bytes)
    if bit_depth == 16:
        pixels = np.frombuffer(rows, dtype=">u2").astype(np.uint16)
    else:
        pixels = np.frombuffer(rows, dtype=np.uint8)
    image = (
        pixels.reshape(height, width, channels) if channels > 1 else pixels.reshape(height, width)
    )
    if color_type == 6:
        image = image[:, :, :3]
    return image


def encode_png(image: NDArray[np.uint8] | NDArray[np.uint16]) -> bytes:
    """Encode an 8-bit RGB or 16-bit grayscale image as a PNG."""
    array = np.asarray(image)
    if array.ndim == 3 and array.shape[2] == 3 and array.dtype == np.uint8:
        color_type = 2
        bit_depth = 8
        payload = array
    elif array.ndim == 2 and array.dtype == np.uint16:
        color_type = 0
        bit_depth = 16
        payload = array
    else:
        raise ValueError("PNG encoder expects uint8 RGB or uint16 grayscale")
    height, width = payload.shape[:2]
    raw = bytearray()
    if bit_depth == 16:
        be = payload.astype(">u2", copy=False)
        row_bytes = be.tobytes()
        stride = width * 2
        for row in range(height):
            raw.append(0)
            raw.extend(row_bytes[row * stride : (row + 1) * stride])
    else:
        row_bytes = np.ascontiguousarray(payload).tobytes()
        stride = width * 3
        for row in range(height):
            raw.append(0)
            raw.extend(row_bytes[row * stride : (row + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", width, height, bit_depth, color_type, 0, 0, 0)
    return b"".join(
        [
            _SIGNATURE,
            _chunk(b"IHDR", ihdr),
            _chunk(b"IDAT", zlib.compress(bytes(raw), 9)),
            _chunk(b"IEND", b""),
        ]
    )


def _chunk(kind: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(kind)
    crc = zlib.crc32(data, crc) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", crc)


def _unfilter(raw: bytes, height: int, stride: int, bpp: int) -> bytes:
    out = bytearray(height * stride)
    src = 0
    for row in range(height):
        filter_type = raw[src]
        src += 1
        start = row * stride
        prev = (row - 1) * stride
        for col in range(stride):
            value = raw[src]
            src += 1
            left = out[start + col - bpp] if col >= bpp else 0
            up = out[prev + col] if row else 0
            up_left = out[prev + col - bpp] if row and col >= bpp else 0
            if filter_type == 1:
                value = (value + left) & 0xFF
            elif filter_type == 2:
                value = (value + up) & 0xFF
            elif filter_type == 3:
                value = (value + ((left + up) // 2)) & 0xFF
            elif filter_type == 4:
                value = (value + _paeth(left, up, up_left)) & 0xFF
            elif filter_type != 0:
                raise ValueError(f"unsupported PNG filter {filter_type}")
            out[start + col] = value
    return bytes(out)


def _paeth(left: int, up: int, up_left: int) -> int:
    estimate = left + up - up_left
    dist_left = abs(estimate - left)
    dist_up = abs(estimate - up)
    dist_up_left = abs(estimate - up_left)
    if dist_left <= dist_up and dist_left <= dist_up_left:
        return left
    if dist_up <= dist_up_left:
        return up
    return up_left
