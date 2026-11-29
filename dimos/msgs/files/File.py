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

"""A file by URI (a URDF, a mesh, a texture, ...), with its bytes and sha256 each optional: no data is a header only."""

from __future__ import annotations

import struct
import time

from dimos.types.timestamped import Timestamped

_HEADER = struct.Struct("<dI")
_HASH_LENGTH = struct.Struct("<H")

# Flags in the uri length's top bits, so a File with data and no sha256 is the plain `<ts><uri length><uri><data>`.
_HAS_SHA256 = 1 << 31
_NO_DATA = 1 << 30
_URI_LENGTH = _NO_DATA - 1


class File(Timestamped):
    msg_name = "files.File"

    def __init__(
        self,
        uri: str,
        data: bytes | None = None,
        sha256: str | None = None,
        ts: float | None = None,
    ) -> None:
        self.uri = uri
        # None is a header only; b"" is an empty file.
        self.data = data
        # "sha256:<64 hex>", as an asset's assetInfo version is written.
        self.sha256 = sha256
        self.ts = time.time() if ts is None else ts

    def lcm_encode(self) -> bytes:
        uri = self.uri.encode()
        flags = (_HAS_SHA256 if self.sha256 is not None else 0) | (
            _NO_DATA if self.data is None else 0
        )
        parts = [_HEADER.pack(self.ts, len(uri) | flags), uri]
        if self.sha256 is not None:
            digest = self.sha256.encode()
            parts += [_HASH_LENGTH.pack(len(digest)), digest]
        if self.data is not None:
            parts.append(self.data)
        return b"".join(parts)

    @classmethod
    def lcm_decode(cls, data: bytes, **kwargs: object) -> File:
        ts, length = _HEADER.unpack_from(data)
        at = _HEADER.size + (length & _URI_LENGTH)
        uri = bytes(data[_HEADER.size : at]).decode()
        sha256 = None
        if length & _HAS_SHA256:
            (hash_length,) = _HASH_LENGTH.unpack_from(data, at)
            at += _HASH_LENGTH.size
            sha256 = bytes(data[at : at + hash_length]).decode()
            at += hash_length
        content = None if length & _NO_DATA else bytes(data[at:])
        return cls(uri, content, sha256, ts)

    def __repr__(self) -> str:
        size = "header only" if self.data is None else f"{len(self.data)} bytes"
        return f"File({self.uri!r}, {size}, {self.sha256!r})"
