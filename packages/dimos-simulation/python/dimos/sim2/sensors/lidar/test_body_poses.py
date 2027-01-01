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

"""A complete sample's body poses by name, refused when a pose could not be one."""

import numpy as np
import pytest

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.state import BODY_WIDTH, changes_from, named_world_state, unix_time


def sample(sequence: int, *poses: tuple[float, ...]) -> WorldState:
    rows = np.zeros((len(poses), BODY_WIDTH))
    for row, pose in zip(rows, poses, strict=True):
        row[: len(pose)] = pose
    template = WorldState(sequence=sequence, timestamp=unix_time(sequence), model_revision=1)
    names = ["crate", "lidar"][: len(poses)]
    return WorldState.lcm_decode(named_world_state(template, names, rows).lcm_encode())


def test_each_body_pose_is_found_by_its_path() -> None:
    poses = poses_by_id(sample(1, (1, 2, 3, 0, 0, 0, 1), (0, 0, 1, 0, 0, 1, 0)))
    assert set(poses) == {"crate", "lidar"}
    crate = poses["crate"]
    assert (crate.position.x, crate.position.y, crate.position.z) == (1, 2, 3)
    assert poses["lidar"].orientation.z == 1


def test_a_change_packet_is_not_a_complete_set_of_poses() -> None:
    first = sample(1, (0, 0, 0, 0, 0, 0, 1))
    with pytest.raises(ValueError, match="complete body poses"):
        poses_by_id(changes_from(first, sample(2, (1, 0, 0, 0, 0, 0, 1))))


@pytest.mark.parametrize("pose", [(float("nan"), 0, 0, 0, 0, 0, 1), (0, 0, 0, 0, 0, 0, 2)])
def test_a_pose_that_cannot_be_one_is_refused(pose: tuple[float, ...]) -> None:
    with pytest.raises(ValueError, match="invalid body pose"):
        poses_by_id(sample(1, pose))
