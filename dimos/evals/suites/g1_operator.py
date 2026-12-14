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

"""Synthetic XR coordinator/physics workflows; actual headset acceptance is separate."""

from dimos.evals.agents.g1_operator import FRAMES, grade_operator
from dimos.evals.environments.g1_tracking import TrackingEnvironment, sha256
from dimos.evals.types import EvalCase
from dimos.utils.data import get_data

_MOTION = get_data("99f5e66a2cc244f4c68da3aa557dc0a7/g1_learned_reference") / "reference.npz"
_HASH = "bc15802e0e6c68314f3eb7f5fad6cf818e8914248f1bfc5081f2f374e4163361"
if sha256(_MOTION) != _HASH:
    raise ValueError("Packaged operator initialization checksum mismatch")

SUITE = [
    EvalCase(
        id=f"g1_operator_{policy}_{scenario}_seed{seed}",
        inputs=f"Activate, L3 calibrate, move left hand 4 cm up with {scenario}, release, expire input, recover with L3, Hold and estop. Measure physical wrists, not solver residuals. Synthetic serialized XR, not browser/AVP acceptance.",
        environment=TrackingEnvironment(
            plant_policy=policy,
            frames=FRAMES,
            seed=seed,
            motion=_MOTION,
            motion_sha256=_HASH,
            motion_provenance={"operator_scenario": scenario, "reference_use": "initial pose only"},
            gripper_opening=0.6,
        ),
        grade=grade_operator,
        tags=frozenset(
            {
                "g1",
                "operator",
                policy,
                scenario,
                f"seed{seed}",
                f"{policy}_{scenario}",
                f"{policy}_{scenario}_seed{seed}",
            }
        ),
        timeout_s=60.0,
    )
    for policy in ("holosoma_local", "humanoid_gpt")
    for scenario in ("walk", "turn", "head_turn")
    for seed in range(3)
]
