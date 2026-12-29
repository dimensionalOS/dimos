# Copyright 2025-2026 Dimensional Inc.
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

import numpy as np
import pytest

from dimos.mapping.occupancy.gradient import gradient
from dimos.mapping.occupancy.path_resampling import simple_resample_path, smooth_resample_path
from dimos.mapping.occupancy.visualize_path import visualize_path
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.msgs.nav_msgs.Path import Path
from dimos.msgs.sensor_msgs.Image import Image
from dimos.navigation.spec import NO_HEADING
from dimos.utils.data import get_data


@pytest.fixture
def costmap() -> OccupancyGrid:
    return gradient(
        OccupancyGrid(np.load(get_data("e1cf83464442fb284b6f7ba2752546fc/occupancy_simple.npy"))),
        max_distance=1.5,
    )


@pytest.mark.parametrize(
    ("method", "expected_image"),
    [
        ("simple", "0b5c454ed6cc66cf4446ce4a246464ae/resample_path_simple.png"),
        ("smooth", "6cc0dfd80bada94f2ab1bb577e2ec173/resample_path_smooth.png"),
    ],
)
def test_resample_path(costmap, planned_path, method, expected_image) -> None:
    goal_pose = Pose(6.15, 10.0, 0, 0, 0, 0, 1)
    expected = Image.from_file(get_data(expected_image))

    match method:
        case "simple":
            resampled = simple_resample_path(planned_path, goal_pose, 0.1)
        case "smooth":
            resampled = smooth_resample_path(planned_path, goal_pose, 0.1)
        case _:
            raise ValueError(f"Unknown resampling method: {method}")

    actual = visualize_path(costmap, resampled, 0.2, 0.4)
    np.testing.assert_array_equal(actual.data, expected.data)


@pytest.mark.parametrize("length", [0.0, 0.05, 0.25])
def test_smooth_path_ends_at_the_goal_heading(length) -> None:
    path = Path(poses=[PoseStamped(position=[x, 0.0, 0.0]) for x in (0.0, length)])
    goal = Pose(Vector3(length, 0.0, 0.0), Quaternion.from_euler(Vector3(0.0, 0.0, 1.5)))

    resampled = smooth_resample_path(path, goal, 0.1)

    assert resampled.poses[-1].orientation.euler.z == pytest.approx(1.5)


@pytest.mark.parametrize("length", [0.0, 0.05])
def test_short_path_only_turns(length) -> None:
    path = Path(poses=[PoseStamped(position=[x, 0.0, 0.0]) for x in (0.0, length)])
    goal = Pose(Vector3(length, 0.0, 0.0), Quaternion.from_euler(Vector3(0.0, 0.0, 1.5)))

    resampled = smooth_resample_path(path, goal, 0.1)

    assert [pose.orientation.euler.z for pose in resampled.poses] == pytest.approx([1.5, 1.5])


@pytest.mark.parametrize("no_heading", [(0.0, 0.0, 0.0, 1.0), NO_HEADING])
def test_short_path_without_a_goal_heading_keeps_its_direction(no_heading) -> None:
    path = Path(poses=[PoseStamped(position=[0.0, y, 0.0]) for y in (0.0, 0.05)])
    goal = Pose(Vector3(0.0, 0.05, 0.0), Quaternion(*no_heading))

    resampled = smooth_resample_path(path, goal, 0.1)

    headings = [pose.orientation.euler.z for pose in resampled.poses]
    assert headings == pytest.approx([np.pi / 2, np.pi / 2])
