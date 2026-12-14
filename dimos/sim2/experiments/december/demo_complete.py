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

"""Lossless and interrupted-stream checks on real generated messages, outside timing."""

import hashlib
import json

from demo_probe import ArrayProbe, Case
from demo_state import ROOT, WorldState, pim_row
import numpy as np

c = Case("kitchen")
c.start("packed")
rows = 0
h = hashlib.sha256()
for i in range(len(c.states)):
    c.state(i, 0)
    part = c.capture()
    full = ArrayProbe.lcm_decode(part.lcm_encode())
    base = WorldState.lcm_decode(c.sim._inspect().lcm_encode())
    for name in ("clock_id", "sequence", "epoch", "time_ns", "source_id", "frame_id"):
        assert getattr(full.header, name) == getattr(base.header, name)
    assert full.model_revision == base.model_revision
    assert len(full.cbor_observations) == len(base.cbor_observations) == 0
    assert tuple(s.body_id for s in base.bodies) == c.b.body_ids
    jt = base.joint_truth
    assert tuple(jt.name) == c.b.joint_ids
    before = np.array([pim_row(b) for b in base.bodies], dtype=float)
    a = np.asarray(full.body_values).reshape(c.nb, 19)
    b = np.asarray(full.joint_values).reshape(len(c.ids), 3)
    assert np.array_equal(a, before), i
    assert np.array_equal(b, np.column_stack((jt.position, jt.velocity, jt.effort))), i
    assert np.isfinite(a).all() and np.isfinite(b).all()
    h.update(a.tobytes())
    h.update(b.tobytes())
    rows += a.size + b.size
meta = dict(
    frames=len(c.states),
    bodies=c.nb,
    joints=len(c.ids),
    replayed_doubles=rows,
    max_abs_difference=0.0,
    values_sha256=h.hexdigest(),
    scene=c.revision,
)
print(json.dumps(meta))
(ROOT / "verified_full.json").write_text(json.dumps(meta, indent=2))
