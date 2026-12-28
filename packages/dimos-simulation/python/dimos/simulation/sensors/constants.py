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

"""Facts of the simulated sensors: their datasheets, and the targets those are quoted on."""

# The lidar noise model's floor on the cosine of incidence, so grazing returns stay finite.
MIN_COS_INCIDENCE = 0.05

# Lidar datasheets quote detection range on a target of this reflectivity (10%).
DATASHEET_REFLECTIVITY = 0.1

# RoboSense's Airy datasheet: 30 m on a 10% target.
AIRY_DATASHEET_RANGE_M = 30.0
# RoboSense's Airy datasheet: up to 120 m across, so 60 m on a bright target.
AIRY_MAX_RANGE_M = 60.0
