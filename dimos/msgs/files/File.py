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

"""A file by URI (a URDF, a mesh, a texture, ...) with its bytes, or with none: a request, or a reply that has none to give."""

from __future__ import annotations

import struct
import time

from dimos.types.timestamped import Timestamped

_HEADER = struct.Struct("<dI")

# A flag in the uri length, so a File with data is the plain `<ts><uri length><uri><data>`.
_NO_DATA = 1 << 30
_URI_LENGTH = _NO_DATA - 1


class File(Timestamped):
    msg_name = "files.File"

    def __init__(self, uri: str, data: bytes | None = None, ts: float | None = None) -> None:
        self.uri = uri
        # None is no data; b"" is an empty file.
        self.data = data
        self.ts = time.time() if ts is None else ts

    def lcm_encode(self) -> bytes:
        uri = self.uri.encode()
        flags = _NO_DATA if self.data is None else 0
        return _HEADER.pack(self.ts, len(uri) | flags) + uri + (self.data or b"")

    @classmethod
    def lcm_decode(cls, data: bytes, **kwargs: object) -> File:
        ts, length = _HEADER.unpack_from(data)
        at = _HEADER.size + (length & _URI_LENGTH)
        uri = bytes(data[_HEADER.size : at]).decode()
        return cls(uri, None if length & _NO_DATA else bytes(data[at:]), ts)

    def __repr__(self) -> str:
        size = "no data" if self.data is None else f"{len(self.data)} bytes"
        return f"File({self.uri!r}, {size})"
