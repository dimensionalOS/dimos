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

"""Fixed values sim2 needs from outside it."""

import numpy as np

# How far an orientation quaternion's length may be from 1: 16 float32 rounding steps, a margin for poses from float32 code (sim2's own float64 poses are ~1e-15 off).
UNIT_QUATERNION_TOLERANCE = 16 * float(np.finfo(np.float32).eps)
# A part's volume may overshoot its spawn point's by one float32 rounding step, as volumes are float scales.
SPAWN_FIT_SLACK = float(np.finfo(np.float32).eps)
# Nanoseconds in a second, a unit.
NS_PER_SECOND = 1_000_000_000
# macOS <sys/event.h> kqueue timer flags (Python's select module has neither): the timer's data is in nanoseconds.
KQ_NOTE_NSECONDS = 0x4
# macOS <sys/event.h>: the timer is never coalesced with others.
KQ_NOTE_CRITICAL = 0x20
# The longest one kqueue timer can wait: its nanoseconds must fit the kevent's signed 64-bit data field.
KQ_MAX_TIMER_S = (2**63 - 1) // NS_PER_SECOND
# Decimal places a startup timing log rounds seconds to: millisecond resolution is plenty to see where load time goes.
STARTUP_LOG_DECIMALS = 3
# Decimals a warning or a refusal shows a measured rate, time or size to.
REPORT_DECIMALS = 2
# Bytes of a header or entity id: an int64.
ID_BYTES = np.dtype(np.int64).itemsize
# Hex digits of a layer's sha256 that name its cache file: an id's 64 bits (two digits a byte), so two different layers never share one.
LAYER_FILE_HASH_DIGITS = 2 * ID_BYTES
# Hex digits of a host driver set's sha256 that name its link folder: the same 64 bits as a layer's cache file, so two different driver sets never share one.
DRIVER_SET_HASH_DIGITS = LAYER_FILE_HASH_DIGITS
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
# A world command posing a kinematic robot's bodies: {"bodies": [paths], "poses": float64 bytes (x, y, z, qx, qy, qz, qw each), "velocities": float64 bytes (vx, vy, vz each), "for_s": how long they carry on at those velocities}.
MOCAP_POSES = "mocap_poses"
# ROS's mark for an IMU with no orientation estimate: the orientation covariance's first element.
ORIENTATION_NOT_PROVIDED = -1.0
# Earth's standard gravity in world axes (z up), m/s².
STANDARD_GRAVITY = (0.0, 0.0, -9.81)
# The density UsdPhysics gives a rigid body that authors no mass, kg/m³.
USD_PHYSICS_DEFAULT_DENSITY = 1000.0
# MuJoCo's quaternions are wxyz; a WorldState row's are xyzw.
XYZW_FROM_WXYZ = [1, 2, 3, 0]
WXYZ_FROM_XYZW = [3, 0, 1, 2]
# mj_objectVelocity and mj_objectAcceleration give angular then linear; a WorldState row has linear then angular.
LINEAR_THEN_ANGULAR = [3, 4, 5, 0, 1, 2]
