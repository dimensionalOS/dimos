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

"""Smoke test of an installed dimos-astar.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path
import sysconfig

import numpy as np

from dimos.navigation.go2.replanning_a_star import min_cost_astar_ext

if __name__ == "__main__":
    # The extension of this environment, not one that a build left in a checkout.
    assert Path(min_cost_astar_ext.__file__).is_relative_to(sysconfig.get_path("platlib"))

    # A wall at y = 10 from the left edge to x = 14. The way around it is on the right.
    grid = np.zeros((20, 20), dtype=np.int8)
    grid[10, :15] = 100
    path = min_cost_astar_ext.min_cost_astar_cpp(grid, 2, 2, 2, 18)
    print(f"{len(path)} cells from {path[0]} to {path[-1]}")
    assert (path[0], path[-1]) == ((2, 2), (2, 18))
    assert all(grid[cell_y, cell_x] == 0 for cell_x, cell_y in path)
    assert max(cell_x for cell_x, _ in path) >= 15
