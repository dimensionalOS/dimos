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

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.fiducial_relocalizer import (
    FiducialConfig,
    FiducialRelocalizer,
    Sighting,
)
from dimos.mapping.relocalization.utils import fix_error
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3

UP = np.array([0.0, 0.0, 1.0])


def wall_tag(tag_id, position, facing):
    """map -> a tag on a wall: x right, y up, z out of its face along *facing*."""
    matrix = np.eye(4)
    matrix[:3, :3] = np.column_stack([np.cross(UP, facing), UP, facing])
    matrix[:3, 3] = position
    return Transform.from_matrix(matrix, frame_id="map/v1", child_frame_id=f"tag_{tag_id}")


def seen(rng, map_to_tag, camera):
    """The tag's pose as detected from *camera* (map frame), with the measured noise, and its range."""
    pose = map_to_tag.to_matrix()
    sight = pose[:3, 3] - camera
    distance = float(np.linalg.norm(sight))
    line = sight / distance
    far = distance > 2.5
    lateral, depth, turn_deg = (0.025, 0.03, 6.0) if far else (0.008, 0.008, 3.0)
    noise = rng.normal(0.0, lateral, 3)
    noise += line * (rng.normal(0.0, depth) - noise @ line)
    rotation = Rotation.from_rotvec(
        rng.normal(0.0, np.radians(turn_deg), 3)
    ) * Rotation.from_matrix(pose[:3, :3])
    if distance > 3.0 and rng.random() < 0.1:
        # Mirrored about the line of sight
        normal = rotation.as_matrix()[:, 2]
        axis = np.cross(normal, -line)
        tilt = np.arctan2(np.linalg.norm(axis), normal @ -line)
        rotation = Rotation.from_rotvec(axis / np.linalg.norm(axis) * 2.0 * tilt) * rotation
    pose[:3, :3] = rotation.as_matrix()
    pose[:3, 3] += noise
    return Transform.from_matrix(pose, frame_id="map/v1"), distance


def test_three_tags_place_the_map_and_the_one_mapped_wrong_is_left_out():
    rng = np.random.default_rng(0)
    truth = Transform(
        translation=Vector3(3.0, -2.0, 0.1),
        rotation=Quaternion.from_euler(Vector3(0.0, 0.0, np.radians(40.0))),
        frame_id="odom",
        child_frame_id="map/v1",
    )
    tags = {
        "25": wall_tag("25", [0.0, 2.0, 1.0], np.array([1.0, 0.0, 0.0])),
        "35": wall_tag("35", [4.0, 6.0, 1.2], np.array([0.0, -1.0, 0.0])),
        "37": wall_tag("37", [6.5, 3.0, 0.9], np.array([-1.0, 0.0, 0.0])),
    }
    # The map has tag 37 half a meter from where it hangs
    wrong = {**tags, "37": wall_tag("37", [6.2, 3.4, 0.9], np.array([-1.0, 0.0, 0.0]))}
    right_map = FiducialRelocalizer(tags, FiducialConfig())
    wrong_map = FiducialRelocalizer(wrong, FiducialConfig())

    # Two seconds of a 30 Hz camera walking through the room
    for frame in range(60):
        camera = np.array([2.0, 3.0, 0.5]) + frame / 59.0 * np.array([1.5, 1.5, 0.0])
        for tag_id, map_to_tag in tags.items():
            detected, distance = seen(rng, map_to_tag, camera)
            sighting = Sighting(100.0 + frame / 30.0, tag_id, truth + detected, distance, 5.0)
            right_map.add(sighting)
            wrong_map.add(sighting)

    assert right_map.solve() is not None
    assert right_map.used == ["25", "35", "37"]

    live_to_map = wrong_map.solve()
    assert wrong_map.used == ["25", "35"]
    assert (live_to_map.frame_id, live_to_map.child_frame_id) == ("odom", "map/v1")
    assert live_to_map.ts == 100.0 + 59 / 30.0
    yaw_error, distance_error = fix_error(live_to_map, truth)
    assert abs(yaw_error) < 1.0
    assert distance_error < 0.05
    # Nothing new since, so nothing to solve
    assert wrong_map.solve() is None
