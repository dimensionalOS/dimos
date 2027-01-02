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

"""Fixed values sim2 needs from outside it."""

import numpy as np

# How far an orientation quaternion's length may be from 1: 16 float32 rounding steps, a margin for poses from float32 code (sim2's own float64 poses are ~1e-15 off).
UNIT_QUATERNION_TOLERANCE = 16 * float(np.finfo(np.float32).eps)
# Nanoseconds in a second, a unit.
NS_PER_SECOND = 1_000_000_000
# A WorldState body row, the wire layout every producer and reader shares: position, xyzw orientation, then linear and angular velocity and acceleration in world axes.
POSITION = slice(0, 3)
ORIENTATION = slice(3, 7)
LINEAR_VELOCITY = slice(7, 10)
ANGULAR_VELOCITY = slice(10, 13)
LINEAR_ACCELERATION = slice(13, 16)
ANGULAR_ACCELERATION = slice(16, 19)
# The entity id of the world itself, which every WorldState producer and reader shares.
WORLD_ID = 0
# The path a producer gives the world itself, also the root tf frame its bodies are placed in.
WORLD_PATH = "world"
# The CborObservation key that names an entity (a CBOR text string), in every complete packet.
PATH = "path"
# The world's CborObservation key for its hardware layout: a CBOR list with one [name, body row index, is robot] per body.
LAYOUT = "hardware_layout"
