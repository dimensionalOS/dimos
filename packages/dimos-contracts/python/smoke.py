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

"""Smoke test of an installed dimos-contracts.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

import numpy as np

from dimos.agents.agent_spec import AgentSpec
from dimos.mapping.models import LatLon
from dimos.mapping.occupancy.gradient import gradient
from dimos.mapping.occupancy.inflation import simple_inflate
from dimos.mapping.utils.distance import distance_in_meters
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.navigation.go2.replanning_a_star.spec import NavigationInterfaceSpec
from dimos.spec.utils import is_spec

if __name__ == "__main__":
    for contract in (AgentSpec, NavigationInterfaceSpec):
        assert is_spec(contract), contract

    # One degree of latitude is about 111 km.
    meters = distance_in_meters(LatLon(45.0, 25.0), LatLon(46.0, 25.0))
    assert 110_000 < meters < 112_000, meters

    cells = np.zeros((10, 10), dtype=np.int8)
    cells[4:6, 4:6] = 100
    grid = OccupancyGrid(grid=cells, resolution=0.1)
    cost = gradient(grid, obstacle_threshold=50, max_distance=1.0).grid
    assert cost[4, 4] == 100 and cost[3, 4] > cost[0, 4], cost
    inflated = simple_inflate(grid, 0.1).grid
    assert inflated[3, 4] == 100 and inflated[0, 0] == 0, inflated
    print("the contracts import, and a grid gets its gradient and its inflation")
