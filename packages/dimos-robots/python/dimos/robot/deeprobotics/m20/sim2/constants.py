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

"""Facts of the M20's sensors, its sim scene's source data and the libraries the sim builds on."""

# The Airy's built-in IMU rate (Hz).
AIRY_IMU_HZ = 200.0
# The Yesense's output rate on the M20 (yesense_node, 200 Hz frames).
YESENSE_HZ = 200.0
# MuJoCo refuses a mesh of fewer points.
MESH_MIN_POINTS = 4
# The files SQLite keeps beside a database, named by appending these to its path.
SQLITE_SIDECARS = ("-wal", "-shm", "-journal")

# The largest denominator a video frame rate is given with: rates are whole or NTSC-style n/1001 (29.97 = 30000/1001).
VIDEO_RATE_DENOMINATOR = 1001

# The sRGB standard's (IEC 61966-2-1) transfer curve to linear: values up to the cutoff are linear with this slope, above it ((c + offset) / (1 + offset)) ** gamma.
SRGB_LINEAR_CUTOFF = 0.04045
SRGB_LINEAR_SLOPE = 12.92
SRGB_OFFSET = 0.055
SRGB_GAMMA = 2.4
