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


import pytest

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.sim2.description import scene_revision
from dimos.sim2.physics.interface import capture as capture_state
from dimos.sim2.state import hashed_id

# The physics step the backend fixture steps at, which numbers its samples.
STEP_NS = 2_000_000


@pytest.fixture
def poses(backend, world):
    """Samples at ``time_ns`` of simulation, numbered as the simulator numbers them (one per step)."""

    def capture(time_ns=0):
        header = SampleHeader(
            time_ns=time_ns, source_id=hashed_id("sim/observations"), sequence=time_ns // STEP_NS
        )
        return capture_state(backend, header, scene_revision(world))

    return capture
