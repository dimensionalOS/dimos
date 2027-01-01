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

"""Smoke test of an installed dimos-mapping.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path
import subprocess
import sys

import numpy as np

from dimos.mapping.occupancy.gradient import gradient
from dimos.mapping.occupancy.inflation import simple_inflate
from dimos.mapping.pointclouds.occupancy import height_cost_occupancy
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def post_on_a_floor() -> PointCloud2:
    """4 m of floor with a post in the middle, 1 m high and 0.2 m in radius."""
    axis = np.arange(-2.0, 2.0, 0.05)
    cell_x, cell_y = np.meshgrid(axis, axis)
    height = np.where(np.hypot(cell_x, cell_y) < 0.2, 1.0, 0.0)
    return PointCloud2.from_numpy(
        np.stack([cell_x, cell_y, height], axis=-1).reshape(-1, 3), frame_id="map"
    )


if __name__ == "__main__":
    grid = height_cost_occupancy(post_on_a_floor(), resolution=0.05)
    inflated = simple_inflate(grid, 0.3)
    cost = gradient(inflated)
    near, middle, far = Vector3(0.4, 0, 0), Vector3(1.0, 0, 0), Vector3(1.5, 0, 0)
    print(f"{grid}: {grid.occupied_cells} cells occupied, {inflated.occupied_cells} inflated")
    assert grid.occupied_cells > 0
    assert (grid.cell_value(near), inflated.cell_value(near)) == (0, 100)
    assert 100 == cost.cell_value(near) > cost.cell_value(middle) > cost.cell_value(far) > 0

    dimos = Path(sys.executable).with_name("dimos")
    shown = subprocess.run(
        [dimos, "map", "--help"], check=True, stdout=subprocess.PIPE, text=True
    ).stdout
    for command in ("rename", "pose-fill", "view"):
        assert command in shown, f"dimos map has no {command}"
