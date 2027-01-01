# Copyright 2026-2027 Dimensional Inc.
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
import math
from pathlib import Path
import subprocess
import sys
from typing import Any

import pytest

pytest.importorskip("pxr")

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.utils.data import get_data

DUMP = (
    DIMOS_PROJECT_ROOT
    / "packages/dimos-core/crates/dimos-hardware-loader/tests/dump_usd_hardware_golden.py"
)


def tree(root: Path) -> dict[str, bytes]:
    return {
        str(path.relative_to(root)): path.read_bytes()
        for path in sorted(root.rglob("*"))
        if path.is_file()
    }


def same_answers(fresh: Any, kept: Any) -> bool:
    """Equal, but for the last digits of a float: those differ from one machine's math library to the next."""
    if isinstance(fresh, dict) and isinstance(kept, dict):
        return fresh.keys() == kept.keys() and all(
            same_answers(fresh[key], kept[key]) for key in fresh
        )
    if isinstance(fresh, list) and isinstance(kept, list):
        return len(fresh) == len(kept) and all(map(same_answers, fresh, kept))
    if isinstance(fresh, float) and isinstance(kept, float):
        return math.isclose(fresh, kept, rel_tol=1e-9, abs_tol=1e-9)
    return bool(fresh == kept)


def test_stored_usd_hardware_fixtures_match_a_fresh_dump(tmp_path: Path) -> None:
    try:
        stored = get_data("0ed7b0e1aa3a0d37f5f3379b3279dafc/dimos_module_usd_fixtures/usd_hardware")
    except RuntimeError as error:
        pytest.skip(f"USD fixtures not available from the data bucket: {error}")
    subprocess.run([sys.executable, str(DUMP), str(tmp_path)], check=True, capture_output=True)
    fresh, kept = tree(tmp_path), tree(stored)
    assert sorted(fresh) == sorted(kept)
    for name in fresh:
        if Path(name).name == "golden.json":
            same = same_answers(json.loads(fresh[name]), json.loads(kept[name]))
        else:
            same = fresh[name] == kept[name]
        assert same, f"{name} drifted: rerun {DUMP.name}"
