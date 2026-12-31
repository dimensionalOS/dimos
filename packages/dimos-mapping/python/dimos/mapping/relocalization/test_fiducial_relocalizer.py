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

import math

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.fiducial_relocalizer import (
    FiducialConfig,
    FiducialRelocalizer,
    Sighting,
    build_tag_map,
    positions_hold_rotation,
    solve_covariance,
)
from dimos.mapping.relocalization.utils import MapTag, fix_error, load_fiducials, save_fiducials
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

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
    far = distance > 1.5
    lateral, depth, turn_deg = (0.016, 0.019, 6.0) if far else (0.005, 0.005, 3.0)
    noise = rng.normal(0.0, lateral, 3)
    noise += line * (rng.normal(0.0, depth) - noise @ line)
    rotation = Rotation.from_rotvec(
        rng.normal(0.0, np.radians(turn_deg), 3)
    ) * Rotation.from_matrix(pose[:3, :3])
    if distance > 1.9 and rng.random() < 0.1:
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
        rotation=Quaternion.from_euler(
            Vector3(np.radians(-2.0), np.radians(3.0), np.radians(40.0))
        ),
        frame_id="odom",
        child_frame_id="map/v1",
    )
    tags = {
        "25": wall_tag("25", [0.0, 1.25, 1.0], np.array([1.0, 0.0, 0.0])),
        "35": wall_tag("35", [2.5, 3.75, 1.2], np.array([0.0, -1.0, 0.0])),
        "37": wall_tag("37", [4.0, 1.9, 0.9], np.array([-1.0, 0.0, 0.0])),
    }
    # The map has tag 37 half a meter from where it hangs
    wrong = {**tags, "37": wall_tag("37", [3.7, 2.3, 0.9], np.array([-1.0, 0.0, 0.0]))}
    right_map = FiducialRelocalizer(tags, FiducialConfig())
    wrong_map = FiducialRelocalizer(wrong, FiducialConfig())

    # Two seconds of a 30 Hz camera walking through the room
    for frame in range(60):
        camera = np.array([1.25, 1.9, 0.5]) + frame / 59.0 * np.array([0.95, 0.95, 0.0])
        for tag_id, map_to_tag in tags.items():
            detected, distance = seen(rng, map_to_tag, camera)
            sighting = Sighting(100.0 + frame / 30.0, tag_id, truth + detected, distance, 5.0)
            right_map.add(sighting)
            wrong_map.add(sighting)

    assert right_map.solve().used == ["25", "35", "37"]

    solved = wrong_map.solve()
    assert solved.used == ["25", "35"]
    live_to_map = solved.fix.transform
    assert (live_to_map.frame_id, live_to_map.child_frame_id) == ("odom", "map/v1")
    assert live_to_map.ts == 100.0 + 59 / 30.0
    yaw_error, distance_error = fix_error(live_to_map, truth)
    assert abs(yaw_error) < 1.0
    assert distance_error < 0.05
    # The roll and pitch between the frames are solved too
    assert np.degrees(live_to_map.rotation.angle_to(truth.rotation)) < 1.5
    # Nothing new since, so nothing to solve
    assert wrong_map.solve() is None


def test_a_sighting_whose_pose_is_not_finite_is_left_out_of_the_solve():
    rng = np.random.default_rng(0)
    tags = {
        "25": wall_tag("25", [0.0, 1.25, 1.0], np.array([1.0, 0.0, 0.0])),
        "35": wall_tag("35", [2.5, 3.75, 1.2], np.array([0.0, -1.0, 0.0])),
    }
    relocalizer = FiducialRelocalizer(tags, FiducialConfig())
    broken = Transform(translation=Vector3(math.nan, 0.0, 0.0), frame_id="map/v1")
    for frame in range(60):
        camera = np.array([1.25, 1.9, 0.5]) + frame / 59.0 * np.array([0.95, 0.95, 0.0])
        for tag_id, map_to_tag in tags.items():
            detected, distance = seen(rng, map_to_tag, camera)
            relocalizer.add(Sighting(100.0 + frame / 30.0, tag_id, detected, distance, 5.0))
        relocalizer.add(Sighting(100.0 + frame / 30.0, "25", broken, 1.0, 5.0))

    solved = relocalizer.solve()
    assert solved.used == ["25", "35"]
    assert solved.fix.transform.translation.length() < 0.05


def test_a_tag_map_is_built_from_sightings_and_read_back_from_the_map_file(tmp_path):
    rng = np.random.default_rng(0)
    tags = {
        "tag_25": wall_tag("25", [0.0, 1.25, 1.0], np.array([1.0, 0.0, 0.0])),
        "tag_35": wall_tag("35", [2.5, 3.75, 1.2], np.array([0.0, -1.0, 0.0])),
    }
    sightings = []
    for frame in range(60):
        camera = np.array([1.25, 1.9, 0.5]) + frame / 59.0 * np.array([0.95, 0.95, 0.0])
        for tag_id, map_to_tag in tags.items():
            detected, distance = seen(rng, map_to_tag, camera)
            sightings.append(Sighting(100.0 + frame / 30.0, tag_id, detected, distance, 5.0))
    # A tag seen too few times for a pose
    sightings += [sighting._replace(tag_id="tag_37") for sighting in sightings[:10:2]]

    path = tmp_path / "map.db"
    with SqliteStore(path=str(path)) as store:
        store.stream("map_v1_cloud", PointCloud2).append(
            PointCloud2.from_numpy(np.zeros((3, 3), dtype=np.float32), timestamp=0.0), ts=0.0
        )
    built = build_tag_map(sightings, FiducialConfig())
    assert {tag: pose.child_frame_id for tag, pose in built.items()} == {
        "tag_25": "tag_25",
        "tag_35": "tag_35",
    }
    save_fiducials(
        str(path), "map/v1/fiducials", {tag: MapTag(pose, 0.1) for tag, pose in built.items()}
    )

    loaded = load_fiducials(str(path), "map/v1/fiducials")
    assert sorted(loaded) == ["tag_25", "tag_35"]
    for tag_id, pose in loaded.items():
        assert pose.frame_id == "map/v1"
        assert (pose.translation - tags[tag_id].translation).length() < 0.02
        assert np.degrees(pose.rotation.angle_to(tags[tag_id].rotation)) < 5.0

    # An older map's bare number reads as the detector's tag_<n>
    save_fiducials(str(path), "map/v1/fiducials", {"25": MapTag(built["tag_25"], 0.1)})
    assert list(load_fiducials(str(path), "map/v1/fiducials")) == ["tag_25"]


def test_the_solve_covariance_is_each_tags_sigma_and_the_lever_arm_between_tags():
    config = FiducialConfig(position_sigma_m=0.03, orientation_sigma_deg=2.0)
    # One tag at the origin with an orientation: its own sigmas, nothing more
    alone = solve_covariance(np.zeros((1, 3)), np.zeros(1), 1, config)
    np.testing.assert_allclose(np.sqrt(np.diag(alone)), [0.03] * 3 + [math.radians(2.0)] * 3)
    # Four tags 1 m from the origin on the floor plane, none with an orientation: the turn is held by their separation alone
    square = np.array([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0]])
    apart = solve_covariance(square, np.zeros(4), 0, config)
    np.testing.assert_allclose(math.sqrt(apart[0, 0]), 0.03 / 2.0)
    # All four swing about z, two about x
    np.testing.assert_allclose(math.sqrt(apart[5, 5]), 0.03 / 2.0)
    np.testing.assert_allclose(math.sqrt(apart[3, 3]), 0.03 / math.sqrt(2.0))
    # A looser track holds the pose less
    spread = solve_covariance(np.zeros((1, 3)), np.array([0.04]), 1, config)
    np.testing.assert_allclose(math.sqrt(spread[0, 0]), 0.05)


def test_tags_in_a_line_hold_no_rotation_however_many_there_are():
    config = FiducialConfig(position_sigma_m=0.03)
    rng = np.random.default_rng(0)
    along = np.linspace(0.0, 6.0, 8)
    # A corridor's tags, a couple of centimeters off its line
    corridor = np.column_stack([along, rng.normal(0.0, 0.02, 8), rng.normal(0.0, 0.02, 8)])
    assert not positions_hold_rotation(corridor, config)
    room = np.array([[0.0, 0.0, 1.0], [4.0, 0.0, 1.0], [2.0, 3.0, 1.0]])
    assert positions_hold_rotation(room, config)


def test_far_tags_with_no_orientation_place_the_map_by_position_when_three_span_a_plane():
    rng = np.random.default_rng(1)
    truth = Transform(
        translation=Vector3(3.0, -2.0, 0.1),
        rotation=Quaternion.from_euler(
            Vector3(np.radians(-2.0), np.radians(3.0), np.radians(40.0))
        ),
        frame_id="odom",
        child_frame_id="map/v1",
    )
    tags = {
        "25": wall_tag("25", [0.0, 0.0, 1.0], np.array([1.0, 0.0, 0.0])),
        "35": wall_tag("35", [6.0, 0.0, 1.5], np.array([-1.0, 0.0, 0.0])),
        "37": wall_tag("37", [3.0, 5.0, 1.0], np.array([0.0, -1.0, 0.0])),
    }
    # Every tag over 3 m away, past orientation_range_m, so only positions hold the turn
    camera = np.array([3.0, 2.0, 1.2])
    sightings = [
        Sighting(100.0 + frame / 30.0, tag_id, truth + detected, distance, 5.0)
        for frame in range(30)
        for tag_id, map_to_tag in tags.items()
        for detected, distance in [seen(rng, map_to_tag, camera)]
    ]
    three = FiducialRelocalizer(tags, FiducialConfig())
    two = FiducialRelocalizer({tag: tags[tag] for tag in ("25", "35")}, FiducialConfig())
    for sighting in sightings:
        three.add(sighting)
        two.add(sighting)

    solved = three.solve()
    assert solved.used == ["25", "35", "37"]
    assert np.degrees(solved.fix.transform.rotation.angle_to(truth.rotation)) < 1.0
    assert fix_error(solved.fix.transform, truth)[1] < 0.05
    # Two tags leave the turn about the line between them open
    assert two.solve() is None
