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

"""Only candidate assets and live observations are needed at execution time."""

from dataclasses import replace
import json
from pathlib import Path

from delivery_motion import Pinch, Reach, Segment, View
from delivery_program import Program
from insertion import Insertion
import numpy as np
from test_delivery_motion import pick, reference


def test_program_roundtrip_preserves_control_and_needs_no_teacher(tmp_path: Path) -> None:
    first = pick()
    first.ticks["set"] = 505
    second = Segment(
        1,
        800,
        860,
        None,
        {"tote_over": 800, "tote_lower": 815, "tote_close": 850, "tote_lift": 855},
        np.zeros((60, 2, 3)),
        np.zeros((60, 3)),
    )
    second.grips[10, 0] = [-0.14, 0.005, 0.12]
    phase = np.array(["pick"] * 800 + ["carry"] * 60)
    original = Program(
        [first, second],
        phase,
        [Reach(forward_m=0.01), Pinch(vertical=0.42)],
        {0: Insertion(0.06, 3.0)},
    )
    entry = tmp_path / "program.json"
    entry.write_text(json.dumps({"steps": original.write(tmp_path)}))
    recovered = Program.read(entry)
    assert recovered.actions == original.actions
    np.testing.assert_array_equal(recovered.phase, original.phase)
    assert recovered.placement == original.placement
    nominal = replace(reference(), execution_id="new-run")
    view = View(np.eye(3), np.zeros((2, 3)), np.array([0.008, 0.007, 0.052]), np.eye(3))
    assert nominal.wrists is not None
    for k, i in [(0, 110), (0, 600), (1, 810)]:
        a, b = [
            p.follower(k, [nominal] * 860).command(i, nominal, view) for p in (original, recovered)
        ]
        assert a.execution_id == b.execution_id == nominal.execution_id
        assert a.wrists is not None and b.wrists is not None
        np.testing.assert_array_equal(a.wrists, b.wrists)
        assert not np.array_equal(a.wrists, nominal.wrists)
