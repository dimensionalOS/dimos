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

"""The stored USD hardware fixtures (which the Rust port is checked against) still match what Python writes for them today."""

import json
from pathlib import Path
import subprocess
import sys

import pytest

pytest.importorskip("pxr")

from dimos.utils.data import get_data

DUMP = (
    Path(__file__).parents[2]
    / "native/rust/dimos-hardware-loader/tests/dump_usd_hardware_golden.py"
)


def tree(root: Path) -> dict[str, bytes]:
    return {
        str(path.relative_to(root)): path.read_bytes()
        for path in sorted(root.rglob("*"))
        if path.is_file()
    }


def rounded(value: object) -> object:
    """Floats to 9 decimals: a normalized quaternion's last bit differs across platforms, and the Rust check allows 1e-6."""
    if isinstance(value, float):
        return round(value, 9) + 0.0
    if isinstance(value, list):
        return [rounded(item) for item in value]
    if isinstance(value, dict):
        return {key: rounded(item) for key, item in value.items()}
    return value


def test_stored_usd_hardware_fixtures_match_a_fresh_dump(tmp_path: Path) -> None:
    try:
        stored = get_data("dimos_module_usd_fixtures/usd_hardware")
    except RuntimeError as error:
        pytest.skip(f"USD fixtures not available from Git LFS: {error}")
    subprocess.run([sys.executable, str(DUMP), str(tmp_path)], check=True, capture_output=True)
    fresh, kept = tree(tmp_path), tree(stored)
    assert sorted(fresh) == sorted(kept)
    for name in fresh:
        if name.endswith(".json"):
            same = rounded(json.loads(fresh[name])) == rounded(json.loads(kept[name]))
        else:
            same = fresh[name] == kept[name]
        assert same, f"{name} drifted: rerun {DUMP.name}"
