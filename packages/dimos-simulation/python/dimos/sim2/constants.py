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
# Bytes per pixel of the 8-bit RGB images the usdcam worker writes.
RGB_BYTES = 3
# Decimal places a startup timing log rounds seconds to: millisecond resolution is plenty to see where load time goes.
STARTUP_LOG_DECIMALS = 3
# Bytes of a header or entity id: an int64.
ID_BYTES = np.dtype(np.int64).itemsize
# Hex digits of a layer's sha256 that name its cache file: an id's 64 bits (two digits a byte), so two different layers never share one.
LAYER_FILE_HASH_DIGITS = 2 * ID_BYTES
# Entity paths remembered decoded: more than any scene has entities, so a steady stream never decodes one twice.
ENTITY_PATH_CACHE = 65536
# Producers whose path naming is remembered: a world has one physics producer, plus a few on a handoff.
NAMING_CACHE = 8
# CBOR observations larger than this are checked every time rather than remembered.
REMEMBERED_OBSERVATION_BYTES = 64 * 1024
# Valid observations remembered: with REMEMBERED_OBSERVATION_BYTES, at most 2 MiB.
REMEMBERED_OBSERVATIONS = 32
# A WorldState body row, the wire layout every producer and reader shares: position, xyzw orientation, then linear and angular velocity and acceleration in world axes.
POSITION = slice(0, 3)
ORIENTATION = slice(3, 7)
LINEAR_VELOCITY = slice(7, 10)
ANGULAR_VELOCITY = slice(10, 13)
LINEAR_ACCELERATION = slice(13, 16)
ANGULAR_ACCELERATION = slice(16, 19)
# Earth's standard gravity in world axes (z up), m/s².
STANDARD_GRAVITY = (0.0, 0.0, -9.81)
# The density UsdPhysics gives a rigid body that authors no mass, kg/m³.
USD_PHYSICS_DEFAULT_DENSITY = 1000.0
