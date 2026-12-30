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

"""Validation and lookup for complete named rigid-body pose samples."""

import numpy as np
from numpy.typing import NDArray

from dimos.msgs.raw.geometry_msgs.Point import Point
from dimos.msgs.raw.geometry_msgs.Pose import Pose
from dimos.msgs.raw.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.constants import UNIT_QUATERNION_TOLERANCE
from dimos.sim2.state import ORIENTATION, POSITION, body_ids, body_names, body_rows


def pose_array(pose: Pose) -> NDArray[np.float64]:
    """A pose as [x, y, z, qx, qy, qz, qw], the layout the lidar raycasters take."""
    position, orientation = pose.position, pose.orientation
    return np.asarray(
        [
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        ]
    )


def poses_by_id(sample: WorldState) -> dict[str, Pose]:
    ids = body_ids(sample)
    if sample.incremental or len(set(ids)) != len(ids):
        raise ValueError("complete body poses require unique IDs and matching count")
    rows = body_rows(sample)
    if not np.isfinite(rows).all() or not np.allclose(
        np.linalg.norm(rows[:, ORIENTATION], axis=1), 1, atol=UNIT_QUATERNION_TOLERANCE
    ):
        raise ValueError("invalid body pose")
    return {
        name: Pose(position=Point(*row[POSITION]), orientation=Quaternion(*row[ORIENTATION]))
        for name, row in zip(body_names(sample), rows, strict=True)
    }
