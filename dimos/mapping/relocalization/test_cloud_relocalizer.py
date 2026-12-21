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
from types import SimpleNamespace

import numpy as np
import pydantic
import pytest
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization import cloud_relocalizer
from dimos.mapping.relocalization.cloud_relocalizer import MID360, CloudRelocalizer
from dimos.mapping.relocalization.fusion import MapFix
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def _surfaces(rng, faces, count=6000):
    """Points spread over *faces*, each a function of two numbers in 0-1."""
    picks = rng.integers(len(faces), size=count)
    return np.asarray([faces[pick](*rng.uniform(0, 1, 2)) for pick in picks], dtype=np.float32)


def _sigmas(premap, live):
    """Sigmas of the pose's six axes for *live* refined into *premap* from a start sure to 0.2 m and 2 deg."""
    relocalizer = CloudRelocalizer(PointCloud2.from_numpy(premap).pointcloud, MID360)
    attempt = relocalizer.attempt(
        PointCloud2.from_numpy(live).pointcloud,
        "world",
        "map",
        MapFix(
            Transform(frame_id="world", child_frame_id="map"),
            np.diag(
                [0.2**2, 0.2**2, 0.05**2, *[math.radians(0.5) ** 2] * 2, math.radians(2.0) ** 2]
            ),
        ),
    )
    assert attempt.fix is not None
    return np.sqrt(np.diag(attempt.fix.covariance))


def test_the_covariance_is_wide_only_where_the_surroundings_do_not_hold_the_match():
    rng = np.random.default_rng(0)
    floor_and_walls = [
        lambda u, v: [u * 12, v * 2, 0],
        lambda u, v: [u * 12, 0, v * 3],
        lambda u, v: [u * 12, 2, v * 3],
    ]
    ends = [lambda u, v: [0, u * 2, v * 3], lambda u, v: [12, u * 2, v * 3]]
    room = _surfaces(rng, [*floor_and_walls, *ends])
    corridor = _surfaces(rng, floor_and_walls)
    # A scan of the middle of the corridor, which looks the same anywhere along it
    middle = corridor[(corridor[:, 0] > 4) & (corridor[:, 0] < 8)]
    walled, open_ended = _sigmas(room, room), _sigmas(corridor, middle)
    # Walls on every side: about the error the points share, 5 cm
    assert np.all(walled[:3] < 0.10)
    # and roll, pitch and yaw about the turn error the points share, 0.3 deg
    assert np.all(np.degrees(walled[3:]) < 0.5)
    # Along the corridor the match is as loose as its start, across it still tight
    assert open_ended[0] > 0.15
    assert open_ended[1] < 0.10


def test_relocalizer_refuses_below_its_own_threshold(monkeypatch):
    """One config surface: the relocalizer holds the knobs and the accept decision."""
    placement = np.eye(4)
    placement[:3, 3] = [3.0, -1.0, 0.0]  # the map is 3 m +x of where the robot thought
    result = SimpleNamespace(transformation=placement, fitness=0.4, inlier_rmse=0.1)
    aligned = cloud_relocalizer._Alignment(result, None, None)
    monkeypatch.setattr(CloudRelocalizer, "_prepare", lambda self, cloud: None)
    monkeypatch.setattr(CloudRelocalizer, "_align", lambda self, cloud, initial: aligned)
    monkeypatch.setattr(CloudRelocalizer, "_match_covariance", lambda self, aligned: np.eye(6))

    def relocalizer(threshold):
        return CloudRelocalizer(None, MID360.model_copy(update={"fitness_threshold": threshold}))

    assert relocalizer(0.5).relocalize(None, "world", "map") is None
    refused = relocalizer(0.5).attempt(None, "world", "map")
    assert refused.fix is None and refused.result.fitness == 0.4

    # Accepted: open3d places the live cloud in the map, the TF tree wants the
    # other direction, and relocalize() is what turns one into the other.
    tf = relocalizer(0.3).relocalize(None, "world", "map")
    assert (tf.frame_id, tf.child_frame_id) == ("world", "map")
    np.testing.assert_allclose(tf.to_matrix(), np.linalg.inv(placement), atol=1e-9)


def test_no_config_without_naming_a_rig():
    """The scales are per-rig, so there is no bare RelocalizeConfig() to fall into."""
    assert cloud_relocalizer.DEFAULT_PRESET in cloud_relocalizer.PRESETS
    assert cloud_relocalizer.PRESETS["mid360"] is MID360
    with pytest.raises(pydantic.ValidationError):
        cloud_relocalizer.RelocalizeConfig()


def _room(rng):
    """Points on the walls, floor and a few boxes of a 12 x 8 m room."""
    faces = []
    for _ in range(6000):
        u, v = rng.uniform(0, 1, 2)
        faces.append(
            [
                [u * 12, v * 8, 0],
                [0, u * 8, v * 3],
                [12, u * 8, v * 3],
                [u * 12, 0, v * 3],
                [u * 12, 8, v * 3],
                [2 + u, 2 + v, 1],
                [7 + 2 * u, 5, v * 2],
            ][rng.integers(7)]
        )
    return np.asarray(faces, dtype=np.float32)


def test_a_near_fix_is_refined_by_icp_alone():
    rng = np.random.default_rng(0)
    room = _room(rng)
    relocalizer = CloudRelocalizer(PointCloud2.from_numpy(room).pointcloud, MID360)
    # The live world sits 0.3 m and 3 deg off the map, and the current fix is off by that much.
    truth = Transform(
        translation=Vector3(0.3, -0.2, 0.0),
        rotation=Quaternion.from_euler(Vector3(0.0, 0.0, np.radians(3.0))),
        frame_id="world",
        child_frame_id="map",
    )
    world_room = (truth.to_matrix() @ np.c_[room, np.ones(len(room))].T).T[:, :3]
    live = PointCloud2.from_numpy(world_room.astype(np.float32)).pointcloud
    near = Transform(frame_id="world", child_frame_id="map")
    fix = relocalizer.attempt(live, "world", "map", MapFix(near, np.eye(6) * 1e-4)).fix.transform
    assert fix is not None
    assert (fix.translation - truth.translation).length() < 0.05


def test_a_match_keeps_its_tilt():
    rng = np.random.default_rng(0)
    # A room 30 m from the map's origin, where a tilt about that origin moves it most
    room = _room(rng) + np.array([30.0, 0.0, 0.0], dtype=np.float32)
    relocalizer = CloudRelocalizer(PointCloud2.from_numpy(room).pointcloud, MID360)
    truth = Transform(
        rotation=Quaternion.from_euler(Vector3(0.0, np.radians(0.5), 0.0)),
        frame_id="world",
        child_frame_id="map",
    )
    world_room = (truth.to_matrix() @ np.c_[room, np.ones(len(room))].T).T[:, :3]
    live = PointCloud2.from_numpy(world_room.astype(np.float32)).pointcloud
    near = Transform(frame_id="world", child_frame_id="map")
    fix = relocalizer.attempt(live, "world", "map", MapFix(near, np.eye(6) * 1e-4)).fix.transform
    assert abs(np.degrees(fix.rotation.euler.y) - 0.5) < 0.1
    middle = np.array([*room.mean(axis=0), 1.0])
    apart = (fix.to_matrix() - truth.to_matrix()) @ middle
    assert np.linalg.norm(apart[:3]) < 0.05


def test_from_matrix_inverse_matches_linalg_inv():
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("xyz", [0.1, -0.2, 1.3]).as_matrix()
    T[:3, 3] = [1.5, -2.0, 0.3]
    tf = Transform.from_matrix(T, frame_id="map", child_frame_id="world").inverse()
    assert (tf.frame_id, tf.child_frame_id) == ("world", "map")
    np.testing.assert_allclose(tf.to_matrix(), np.linalg.inv(T), atol=1e-9)


def test_a_start_tighter_than_icp_reaches_is_not_rerun(monkeypatch):
    rng = np.random.default_rng(0)
    room = _surfaces(
        rng,
        [
            lambda u, v: [u * 12, v * 2, 0],
            lambda u, v: [u * 12, 0, v * 3],
            lambda u, v: [u * 12, 2, v * 3],
            lambda u, v: [0, u * 2, v * 3],
            lambda u, v: [12, u * 2, v * 3],
        ],
    )
    relocalizer = CloudRelocalizer(PointCloud2.from_numpy(room).pointcloud, MID360)
    runs = []
    refine = relocalizer._refine
    monkeypatch.setattr(relocalizer, "_refine", lambda *args: runs.append(1) or refine(*args))
    start = Transform(frame_id="world", child_frame_id="map")
    live = PointCloud2.from_numpy(room).pointcloud
    tight = np.diag([0.02**2] * 3 + [math.radians(0.1) ** 2] * 3)
    assert relocalizer.attempt(live, "world", "map", MapFix(start, tight)).fix is not None
    assert len(runs) == 1
    loose = np.diag(
        [0.2**2, 0.2**2, 0.05**2, *[math.radians(0.5) ** 2] * 2, math.radians(2.0) ** 2]
    )
    relocalizer.attempt(live, "world", "map", MapFix(start, loose))
    assert len(runs) == 1 + 13
