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

"""Learned locomotion with/without wrist constraints; isolated native physics."""

import json

from dimos.evals.environments.g1_tracking import TrackingEnvironment, grade_dense, sha256
from dimos.evals.types import EvalCase
from dimos.utils.data import get_data

_DATA = get_data("99f5e66a2cc244f4c68da3aa557dc0a7/g1_learned_reference")
_REFERENCES = {
    ".": "bc15802e0e6c68314f3eb7f5fad6cf818e8914248f1bfc5081f2f374e4163361",
    "wrists": "2e9c5aa73ba6118ed7eaee12abdee0159829a8d93504adf86d36b7cb0de345e9",
}
_PROTOCOLS = {
    ".": "53cc06a23ae90d7491cbba2d57511d378914d77151ca5cafd4731614e28bbb2a",
    "wrists": "009be742e20909eaad0425aae77a49432ddb5882e5c4f5a590de798e4511111b",
}

SUITE: list[EvalCase] = []
for variant, checksum in _REFERENCES.items():
    motion = _DATA / variant / "reference.npz"
    protocol_file = _DATA / variant / "protocol.json"
    if sha256(motion) != checksum or sha256(protocol_file) != _PROTOCOLS[variant]:
        raise ValueError("Packaged learned-reference checksum mismatch")
    protocol = json.loads(protocol_file.read_text())
    label = "base" if variant == "." else variant
    SUITE.append(
        EvalCase(
            id=f"g1_learned_reference_{label}_seed0",
            inputs="Track the same learned start/walk/stop reference, with or without prescribed wrist goals. Generated-reference fidelity only; not live controls or tote success.",
            environment=TrackingEnvironment(
                motion=motion,
                motion_sha256=checksum,
                motion_provenance=protocol,
                frames=240,
                seed=0,
                plant_policy="holosoma_local",
            ),
            grade=grade_dense,
            tags=frozenset({"g1", "dense", "learned_reference", label}),
            timeout_s=90.0,
        )
    )
