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

"""The scene a simulated OpenYAM stands in."""

from pathlib import Path

from dimos.packages.sim2.protocols.scene import Environment

# A table with a cube to reach for, and one spawn point, `arm`, on its top, where the arm's mount plate sits.
ARM_TABLE = Environment(Path(__file__).parent / "environments" / "arm_table.usda")

# The dual rig's table: two spawn points, `left` and `right`, where the real dual OpenYAM mounts its arms.
DUAL_ARM_TABLE = Environment(Path(__file__).parent / "environments" / "dual_arm_table.usda")
