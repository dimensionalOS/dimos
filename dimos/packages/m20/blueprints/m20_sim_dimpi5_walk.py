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

"""A simulated M20 navigating the street dimpi5 walked (its Point-LIO map), among four pedestrians walking stretches of that same walk: send it a goal from Controller."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.packages.m20.blueprints.m20 import m20_sim
from dimos.packages.sim2.modules.pedestrian.module import PedestrianSim
from dimos.packages.sim2.protocols.environments import DIMPI5_WALK

MOUNTS = DIMPI5_WALK.mounts

# Each walker: its spawn point, its pace (people on a street walk at different ones), and its route, where the recorder walked from that spawn point on, as (x, y) in metres (map_environment.py writes them).
WALKERS = [
    (
        MOUNTS.walker_0,
        1.3,
        [
            (0.0, 0.0),
            (1.28, -0.95),
            (2.53, -1.72),
            (3.68, -2.61),
            (4.94, -3.43),
            (6.12, -4.28),
            (7.33, -5.13),
        ],
    ),
    (
        MOUNTS.walker_1,
        1.1,
        [
            (0.0, 0.0),
            (0.7, -1.36),
            (1.67, -2.48),
            (2.86, -3.43),
            (4.0, -4.36),
            (5.18, -5.2),
            (6.36, -6.16),
        ],
    ),
    (
        MOUNTS.walker_2,
        1.4,
        [(0.0, 0.0), (1.23, -0.81), (2.21, -1.55), (2.82, -2.01), (3.98, -3.01), (5.19, -3.96)],
    ),
    (
        MOUNTS.walker_3,
        1.2,
        [
            (0.0, 0.0),
            (1.19, -0.99),
            (1.86, -2.27),
            (2.43, -3.63),
            (2.96, -4.02),
            (3.19, -4.47),
            (4.37, -5.45),
        ],
    ),
]

m20_sim_dimpi5_walk = autoconnect(
    m20_sim(DIMPI5_WALK, MOUNTS.robot),
    *(PedestrianSim.attach(mount, route=route, speed=speed) for mount, speed, route in WALKERS),
)
