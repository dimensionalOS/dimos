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

import os
from pathlib import Path

import pytest

from dimos.utils.usd_utils import read_cache
from dimos.utils.usd_utils.frames import usd_top_frame

pytest.importorskip("pxr")


def _scene(tmp_path: Path, top: str) -> str:
    (tmp_path / "part.usda").write_text(
        f'#usda 1.0\n(defaultPrim = "{top}")\ndef Xform "{top}" {{}}\n'
    )
    return "#usda 1.0\n(\n    subLayers = [@part.usda@]\n)\n"


def test_a_sublayer_changing_on_disk_is_read_again(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(read_cache, "READ_CACHE", tmp_path / "cache")
    root = _scene(tmp_path, "first")
    key = read_cache.content_key(root, tmp_path)
    assert key is not None
    # The sublayer rewritten, its size and mtime with it: a new process (no key in memory) keys it anew.
    _scene(tmp_path, "second_name")
    os.utime(tmp_path / "part.usda", ns=(1, 1))
    read_cache._keys.clear()
    assert read_cache.content_key(root, tmp_path) != key


def test_a_read_is_answered_from_disk_for_an_unchanged_layer(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(read_cache, "READ_CACHE", tmp_path / "cache")
    usd = '#usda 1.0\n(defaultPrim = "robot")\ndef Xform "robot" {}\n'
    assert usd_top_frame(usd, tmp_path) == "robot"
    assert len(list((tmp_path / "cache").iterdir())) == 1
    read_cache._keys.clear()
    assert usd_top_frame(usd, tmp_path) == "robot"
    assert len(list((tmp_path / "cache").iterdir())) == 1


def test_a_missing_sublayer_is_never_cached(tmp_path: Path) -> None:
    assert (
        read_cache.content_key("#usda 1.0\n(\n    subLayers = [@gone.usda@]\n)\n", tmp_path) is None
    )
