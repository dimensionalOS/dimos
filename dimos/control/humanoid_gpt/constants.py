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

"""G1 training constants from GalaxyGeneralRobotics/Humanoid-GPT (Apache-2.0).

Pinned upstream: 9f9e7b74ecadb532abbb34b6a779d87191a9bbb6,
tracking/constants.py and deploy/constants.py, default 5010 hardware.
All joint arrays use the Unitree DDS order.
"""

import numpy as np

TORQUE_LIMIT = np.array(
    [
        88.0,
        139.0,
        88.0,
        139.0,
        50.0,
        50.0,
        88.0,
        139.0,
        88.0,
        139.0,
        50.0,
        50.0,
        88.0,
        50.0,
        50.0,
        25.0,
        25.0,
        25.0,
        25.0,
        25.0,
        5.0,
        5.0,
        25.0,
        25.0,
        25.0,
        25.0,
        25.0,
        5.0,
        5.0,
    ]
)

DEFAULT_QPOS = np.array(
    [
        0,
        0,
        0.78,
        1,
        0,
        0,
        0,
        -0.1,
        0,
        0,
        0.3,
        -0.2,
        0,
        -0.1,
        0,
        0,
        0.3,
        -0.2,
        0,
        0,
        0,
        0,
        0.2,
        0.3,
        0,
        1.28,
        0,
        0,
        0,
        0.2,
        -0.3,
        0,
        1.28,
        0,
        0,
        0,
    ],
    dtype=np.float32,
)

BASE_KPs = np.array(
    [
        40.17923737,
        99.09842682,
        40.17923737,
        99.09842682,
        28.5012455,
        28.5012455,
        40.17923737,
        99.09842682,
        40.17923737,
        99.09842682,
        28.5012455,
        28.5012455,
        40.17923737,
        28.5012455,
        28.5012455,
        14.25062275,
        14.25062275,
        14.25062275,
        14.25062275,
        14.25062275,
        16.77832794,
        16.77832794,
        14.25062275,
        14.25062275,
        14.25062275,
        14.25062275,
        14.25062275,
        16.77832794,
        16.77832794,
    ],
    dtype=np.float32,
)

BASE_KDs = np.array(
    [
        2.5578897,
        6.30880165,
        2.5578897,
        6.30880165,
        1.81444573,
        1.81444573,
        2.5578897,
        6.30880165,
        2.5578897,
        6.30880165,
        1.81444573,
        1.81444573,
        2.5578897,
        1.81444573,
        1.81444573,
        0.90722287,
        0.90722287,
        0.90722287,
        0.90722287,
        0.90722287,
        1.06814146,
        1.06814146,
        0.90722287,
        0.90722287,
        0.90722287,
        0.90722287,
        0.90722287,
        1.06814146,
        1.06814146,
    ],
    dtype=np.float32,
)

KPs_walking = np.array(
    [
        100,
        100,
        100,
        200,
        80,
        20,
        100,
        100,
        100,
        200,
        80,
        20,
        300,
        300,
        300,
        90,
        60,
        20,
        60,
        20,
        20,
        20,
        90,
        60,
        20,
        60,
        20,
        20,
        20,
    ],
    dtype=np.float32,
)

KDs_walking = np.array(
    [2, 2, 2, 4, 2, 1, 2, 2, 2, 4, 2, 1, 10, 10, 10, 2, 2, 1, 1, 1, 1, 1, 2, 2, 1, 1, 1, 1, 1],
    dtype=np.float32,
)

TRACK_KP = BASE_KPs
TRACK_KD = BASE_KDs
WALK_KP = KPs_walking
WALK_KD = KDs_walking
ACTION_SCALE = 0.25 * TORQUE_LIMIT / TRACK_KP
POLICY_DT = 0.02
