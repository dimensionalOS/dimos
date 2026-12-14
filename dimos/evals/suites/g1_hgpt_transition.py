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

"""Extended-arm HGPT tracking-to-walking physics; not operator acceptance."""

import json

from dimos.evals.environments.g1_tracking import (
    TrackingEnvironment,
    grade_walk_transition,
    sha256,
)
from dimos.evals.types import EvalCase
from dimos.utils.data import get_data

_DATA = get_data("64e90b20e8c30625aa3eec8b9e729ca4/g1_hgpt_walk_transition")
_PROTOCOL = _DATA / "protocol.json"
_MOTION = _DATA / "reference.npz"
_PROTOCOL_SHA256 = "38c2d5b8d598ec7e7bd8520d66f2de70bd2990d1ff0c7032380292421e297929"
_MOTION_SHA256 = "00cdc4c40a5fd24cc0de423611b9ea0263d749c9205743d4fd39f03cd945ecc3"
if sha256(_PROTOCOL) != _PROTOCOL_SHA256 or sha256(_MOTION) != _MOTION_SHA256:
    raise ValueError("Packaged HGPT walking transition checksum mismatch")
_protocol = json.loads(_PROTOCOL.read_text())

SUITE = [
    EvalCase(
        id=f"hgpt_extended_arm_to_walk_seed_{seed}",
        inputs="Extend the right elbow with the tracker, then enter walking at frame 100. Require bounded physical joint speed and actual forward travel. This is native inference physics, not Desktop or headset input.",
        environment=TrackingEnvironment(
            seed=seed,
            frames=_protocol["frames"],
            plant_policy="humanoid_gpt",
            initial_joint_noise_rad=_protocol["initial_joint_noise_rad"],
            motion=_MOTION,
            motion_sha256=_MOTION_SHA256,
            motion_provenance=_protocol,
        ),
        grade=grade_walk_transition,
        tags=frozenset({"g1", "hgpt", "walking_transition", f"seed_{seed}"}),
        timeout_s=90.0,
    )
    for seed in _protocol["seeds"]
]
