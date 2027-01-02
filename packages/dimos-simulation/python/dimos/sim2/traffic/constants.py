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

"""Fixed values of sim2's traffic: array shapes, numerical floors, the traffic map format's defaults and the stand-in bodies' build."""

import numpy as np

# Array shapes: a point (x, y, z), a circle (x, y, radius), a body to keep clear of (x, y, vx, vy, radius), an agent's state (x, y, z, heading, vx, vy), a way ahead (x, y, distance along).
XYZ = 3
CIRCLE_COLUMNS = 3
BODY_COLUMNS = 5
STATE_COLUMNS = 6
WAY_COLUMNS = 3

# Floors that keep a division finite: a length (m), a squared length (m^2), a speed (m/s) and a curvature (1/m).
LENGTH_FLOOR = 1e-9
SQUARED_LENGTH_FLOOR = 1e-12
SPEED_FLOOR = 1e-6
CURVATURE_FLOOR = 1e-4
# A gap (m) the car-following model divides by, never zero.
GAP_FLOOR = 0.01
# A wanted speed (m/s) the car-following model divides by, never zero.
WANTED_SPEED_FLOOR = 0.1
# Pure pursuit's arc: curvature = ARC_CHORD * sin(angle to the aim point) / distance to it.
ARC_CHORD = 2.0
# The car-following model (IDM)'s acceleration exponent, the model's own.
IDM_EXPONENT = 4
SECONDS_PER_MINUTE = 60.0

# The traffic map format's defaults, where a scene leaves an attribute out (README.md lists them).
LANE_SPEED = 8.0
LANE_WANDER = 0.4
WALKWAY_WANDER = 0.8
JUNCTION_GREEN = 20.0
JUNCTION_CLEARANCE = 4.0
ATTRACTOR_RADIUS = 6.0

# The stand-in bodies (m, kg, kg m^2): a person's and a car's mass and inertia, each servo slide's link, a walking look's limb (its mass on its hinge so gravity never swings it).
MASS = {"pedestrian": 70.0, "car": 300.0}
INERTIA = {"pedestrian": (18.0, 18.0, 1.4), "car": (60.0, 80.0, 100.0)}
BODY_CENTER_HEIGHT = 0.8
SLIDE_MASS = 1.0
LIMB_MASS = 0.5
LIMB_INERTIA = 0.01
# The anchor's slide travel (m) either way: one 32-bit step, as MuJoCo refuses a joint range of zero.
HOLD_TRAVEL = float(np.finfo(np.float32).eps)

# The simple look of a person with none of the scene's: legs (capsules), a torso (a box) and a head (a sphere).
LEG_RADIUS, LEG_HEIGHT, LEG_CENTER, LEG_APART = 0.08, 0.72, 0.46, 0.1
LEG_COLOR = (0.18, 0.2, 0.28)
TORSO_CENTER, TORSO_SIZE = 1.18, (0.26, 0.45, 0.58)
HEAD_CENTER, HEAD_RADIUS, SKIN = 1.64, 0.11, (0.87, 0.67, 0.53)
# What a lidar sees of a person with a look: one capsule as tall and wide as the simple person.
PROXY_CENTER, PROXY_RADIUS, PROXY_HEIGHT, PROXY_COLOR = 0.875, 0.225, 1.3, (0.5, 0.5, 0.5)
# The simple look of a car: a body and a cabin (boxes), also what a lidar sees of a car with a look.
CAR_BODY_CENTER, CAR_BODY_SIZE = (0.0, 0.0, 0.62), (4.5, 1.8, 0.75)
CAR_CABIN_CENTER, CAR_CABIN_SIZE, CAR_CABIN_COLOR = (
    (-0.3, 0.0, 1.22),
    (2.4, 1.6, 0.5),
    (0.15, 0.17, 0.2),
)
# a driving car's lamps (linear emission, above the look's bloom threshold): warm-white head, red tail
HEAD_LIGHT = (6.0, 5.6, 4.8)
TAIL_LIGHT = (4.0, 0.15, 0.1)
SHIRTS = [
    (0.25, 0.45, 0.7),
    (0.7, 0.25, 0.25),
    (0.2, 0.55, 0.3),
    (0.85, 0.75, 0.3),
    (0.35, 0.35, 0.38),
    (0.9, 0.9, 0.88),
    (0.45, 0.25, 0.55),
]
PAINT = [
    (0.85, 0.85, 0.83),
    (0.1, 0.1, 0.12),
    (0.55, 0.57, 0.6),
    (0.6, 0.1, 0.1),
    (0.15, 0.25, 0.5),
    (0.3, 0.3, 0.32),
]
