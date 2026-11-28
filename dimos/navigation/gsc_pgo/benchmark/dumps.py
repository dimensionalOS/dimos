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

"""Readers for pgo-eval's `--event-dump` files (a.kf, a.kf.closures)."""

from pathlib import Path

import numpy as np

# a.kf: ts, raw xyz + xyzw, corrected xyz + xyzw per keyframe
KEYFRAME = np.dtype([("ts", "<f8"), ("raw", "<f8", 7), ("corrected", "<f8", 7)])
# one a.kf.closures record: pre pose, id, ts, then the delta with post = delta * pre
CLOSURE_RECORD = np.dtype(
    [
        ("xyz", "<f4", 3),
        ("id", "<u4"),
        ("ts", "<f8"),
        ("q", "<f4", 4),
        ("dt", "<f4", 3),
        ("dq", "<f4", 4),
    ]
)


def read_closures(path: Path) -> list[tuple[float, np.ndarray]]:
    """GSC's closure dump: [(ts, CLOSURE_RECORD per keyframe)] in order."""
    raw = path.read_bytes()
    out, at = [], 0
    while at < len(raw):
        ts = float(np.frombuffer(raw, "<f8", 1, at)[0])
        n = int(np.frombuffer(raw, "<u4", 1, at + 8)[0])
        out.append((ts, np.frombuffer(raw, CLOSURE_RECORD, n, at + 12)))
        at += 12 + n * CLOSURE_RECORD.itemsize
    return out
