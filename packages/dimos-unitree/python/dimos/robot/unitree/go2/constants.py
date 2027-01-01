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

"""Physical constants for the Unitree Go2."""

# Robot footprint in meters. Length is forward x, width is left y.
ROBOT_LENGTH = 0.6858
ROBOT_WIDTH = 0.3175
# Ground to the tallest point, the top of the Mid-360 at walking height plus margin.
ROBOT_HEIGHT = 0.60
# Ground to the base_link origin while standing.
BASE_LINK_HEIGHT = 0.287
# Seconds without a cmd_vel before the robot is told to stop.
CMD_VEL_TIMEOUT = 0.2
