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

"""A 20 ms root/joint mismatch, isolated from transport and receipt freshness."""

from dimos.evals.environments.g1_tracking import TrackingEnvironment, grade_dense
from dimos.evals.types import EvalCase

SUITE = [
    EvalCase(
        id=f"g1_large_box_delay_{delay}_seed_{seed}",
        inputs="Compare synchronized state with a 20 ms older root pose/velocity while retaining current encoder and gyro observations. This is a controlled latency experiment, not a reconstruction of a historical fault.",
        environment=TrackingEnvironment(seed=seed, root_delay_frames=delay),
        grade=grade_dense,
        tags=frozenset({"g1", "dense", "root_delay"}),
        timeout_s=60.0,
    )
    for seed in (0, 1, 2)
    for delay in (0, 1)
]
