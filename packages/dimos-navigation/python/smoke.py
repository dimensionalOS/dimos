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

"""Smoke test of an installed dimos-navigation.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from importlib.metadata import version
from importlib.util import find_spec
from pathlib import Path as FilePath
import subprocess
import sys
import sysconfig

import numpy as np

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.navigation.go2.replanning_a_star import min_cost_astar, min_cost_astar_ext
from dimos.navigation.go2.replanning_a_star.global_planner import GlobalPlanner

if __name__ == "__main__":
    # The planner searches with the compiled extension, and that is the one of the
    # dimos-astar wheel in this environment.
    assert min_cost_astar._astar_cpp is min_cost_astar_ext.min_cost_astar_cpp
    assert FilePath(min_cost_astar_ext.__file__).is_relative_to(sysconfig.get_path("platlib"))

    # A room of 3 m with a wall at x = 1.5 m from y = 1 m to y = 2 m. The robot stands left
    # of the wall and the goal is right of it, so the path has to round an end of the wall.
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[20:40, 30] = 100
    costmap = OccupancyGrid(grid=grid, resolution=0.05, origin=Pose(), frame_id="world")
    planner = GlobalPlanner(robot_width=0.3, robot_rotation_diameter=0.6)
    paths: list[Path] = []
    planner.path.subscribe(paths.append)
    planner.handle_global_costmap(costmap)
    planner.handle_odom(PoseStamped(position=[1.0, 1.5, 0.0]))
    planner.handle_goal_request(PoseStamped(position=[2.5, 1.5, 0.0]))
    planner.stop()

    # The planner publishes an empty path when it takes a goal and when it stops.
    (plan,) = (path for path in paths if path.poses)
    start, end = plan.poses[0], plan.poses[-1]
    print(
        f"{len(plan.poses)} poses from ({start.x:.2f}, {start.y:.2f}) to ({end.x:.2f}, {end.y:.2f})"
    )
    assert (round(start.x, 1), round(start.y, 1)) == (1.0, 1.5)
    assert (round(end.x, 1), round(end.y, 1)) == (2.5, 1.5)
    assert all(costmap.cell_value(pose.position) == 0 for pose in plan.poses)
    assert any(not 1.0 <= pose.y <= 2.0 for pose in plan.poses)

    # The benchmark is an extra, and it needs the simulation. Its command says so.
    assert find_spec("mujoco") is None
    dimos = FilePath(sys.executable).with_name("dimos")
    subprocess.run([dimos, "nav-bench", "--help"], check=True, stdout=subprocess.DEVNULL)
    score = subprocess.run([dimos, "nav-bench", "score", "."], stderr=subprocess.PIPE, text=True)
    assert score.returncode == 1
    install = f"pip install dimos-simulation=={version('dimos-core')}"
    assert score.stderr == f"nav-bench needs dimos-simulation: {install}\n", score.stderr
