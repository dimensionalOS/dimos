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

"""A simulated M20 on the loop dimpi5 walked around two blocks (1.4 km, its Point-LIO map loop-closed in the Map Editor, fit as primitives at four fidelities), among four pedestrians walking stretches of that same walk: send it a goal from Controller."""

from dimos.core.coordination.blueprints import autoconnect
from dimos.packages.m20.blueprints.m20 import m20_sim
from dimos.packages.sim2.modules.pedestrian.module import PedestrianSim
from dimos.packages.sim2.protocols.environments import DIMPI5_LOOP

# Every level shares the walk's spawn points.
MOUNTS = DIMPI5_LOOP[0].mounts

# Each walker: its spawn point, its pace (people on a street walk at different ones), and its route, where the recorder walked from that spawn point on, as (x, y) in metres (map_environment.py writes them).
WALKERS = [
    (
        MOUNTS.walker_0,
        1.3,
        [
            (0.0, 0.0),
            (1.41, -0.56),
            (2.8, -1.24),
            (4.13, -1.94),
            (5.54, -2.58),
            (6.92, -3.18),
            (8.23, -3.77),
        ],
    ),
    (
        MOUNTS.walker_1,
        1.1,
        [
            (0.0, 0.0),
            (0.66, 1.35),
            (1.45, 2.63),
            (1.95, 4.09),
            (2.35, 5.5),
            (2.72, 7.03),
            (3.21, 8.48),
        ],
    ),
    (
        MOUNTS.walker_2,
        1.4,
        [
            (0.0, 0.0),
            (0.03, -1.58),
            (0.28, -3.0),
            (0.79, -4.49),
            (1.28, -5.84),
            (1.68, -7.32),
            (1.97, -8.87),
        ],
    ),
    (
        MOUNTS.walker_3,
        1.2,
        [
            (0.0, 0.0),
            (-1.53, 0.46),
            (-2.91, 0.79),
            (-4.36, 1.19),
            (-5.88, 1.54),
            (-7.31, 1.77),
            (-8.78, 2.06),
        ],
    ),
]


_WALKING = [
    PedestrianSim.attach(mount, route=route, speed=speed) for mount, speed, route in WALKERS
]

# The loop at each fidelity: only its ground, then its 10, 100 and 1000 biggest things on it.
m20_sim_dimpi5_loop_0 = autoconnect(m20_sim(DIMPI5_LOOP[0], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_10 = autoconnect(m20_sim(DIMPI5_LOOP[10], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_100 = autoconnect(m20_sim(DIMPI5_LOOP[100], MOUNTS.robot), *_WALKING)
m20_sim_dimpi5_loop_1000 = autoconnect(m20_sim(DIMPI5_LOOP[1000], MOUNTS.robot), *_WALKING)
