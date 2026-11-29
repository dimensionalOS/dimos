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

import struct

import pytest

from dimos.msgs.files.File import File
from dimos.msgs.helpers import resolve_msg_type

_SHA256 = "sha256:" + "ab" * 32


@pytest.mark.parametrize("data", [None, b"", b"\x00mesh bytes\xff"])
@pytest.mark.parametrize("sha256", [None, _SHA256])
def test_every_field_survives_a_round_trip(data: bytes | None, sha256: str | None) -> None:
    sent = File("meshes/base.obj", data, sha256, ts=12.5)

    received = File.lcm_decode(sent.lcm_encode())

    assert (received.uri, received.data, received.sha256, received.ts) == (
        "meshes/base.obj",
        data,
        sha256,
        12.5,
    )


def test_a_header_and_an_empty_file_differ_on_the_wire() -> None:
    header = File("empty.txt", sha256=_SHA256).lcm_encode()
    empty = File("empty.txt", b"", _SHA256).lcm_encode()

    assert header != empty
    assert File.lcm_decode(header).data is None
    assert File.lcm_decode(empty).data == b""


def test_a_file_with_only_data_is_the_plain_layout() -> None:
    # f64 ts, u32 uri length, uri, data: what a reader of the old File reads.
    assert File("a", b"xy", ts=1.0).lcm_encode() == struct.pack("<dI", 1.0, 1) + b"axy"


def test_its_name_resolves_to_it() -> None:
    assert resolve_msg_type("files.File") is File
