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
# The lidar noise model's floor on the cosine of incidence, as dimos.simulation's SimLidar caps it: grazing returns stay finite.
MIN_COS_INCIDENCE = 0.05

# The height the recording aic_loop1's camera rode over the ground on its walk (m).
AIC_WALK_CAMERA_HEIGHT_M = 1.26

# MuJoCo refuses a mesh of fewer points.
MESH_MIN_POINTS = 4
# How deep a shader input's connections are followed before it counts as unreadable (a guard against cycles).
SHADER_MAX_DEPTH = 8
