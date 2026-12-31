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

import asyncio
import math
from types import SimpleNamespace

import numpy as np
import pytest
from reactivex import Subject

from dimos.mapping.relocalization.fiducial_relocalizer import FiducialConfig, FiducialRelocalizer
from dimos.mapping.relocalization.fusion import read_pose
from dimos.mapping.relocalization.modules.fiducial_relocalization import FiducialRelocalization
from dimos.mapping.relocalization.utils import MapTag, save_fiducials, sightings_of
from dimos.memory.store.sqlite import SqliteStore
from dimos.memory.tf import StreamTF
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3D import Detection3D
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.protocol.tf.tf import MultiTBuffer


def _detections(tag_id, in_camera, ts):
    """One tag at *in_camera*, as the detector publishes it."""
    header = Header(ts, "camera")
    tag = Detection3D(
        header=header,
        id=tag_id,
        bbox=BoundingBox3D(
            center=Pose(position=in_camera.translation, orientation=in_camera.rotation),
            size=Vector3(0.1, 0.1, 0.0),
        ),
    )
    return Detection3DArray(header=header, detections=[tag], detections_length=1)


TAG = Transform(translation=Vector3(-0.9, 0.3, 0.4), frame_id="map/v1", child_frame_id="tag_25")
BODY = Transform(translation=Vector3(0.3, 0.0, 0.0), frame_id="odom", child_frame_id="base_link")
MOUNT = Transform(translation=Vector3(0.2, 0.0, 0.0), frame_id="base_link", child_frame_id="camera")
# The premap sits 2 m along the odometry frame, and the camera sees the tag from there
ODOM_TO_MAP = Transform(
    translation=Vector3(2.0, 0.0, 0.0), frame_id="odom", child_frame_id="map/v1"
)
SEEN = (BODY + MOUNT).inverse() + ODOM_TO_MAP + TAG


@pytest.fixture
def started(tmp_path):
    """Start the module on a premap with *tags*: what it publishes, its detections input and its tf edges."""
    built = []

    def start(tags):
        path = tmp_path / "tagged.db"
        with SqliteStore(path=str(path)) as store:
            store.stream("map_v1_cloud", PointCloud2).append(
                PointCloud2.from_numpy(np.zeros((5, 3), dtype=np.float32), timestamp=0.0), ts=0.0
            )
        if tags:
            save_fiducials(
                str(path),
                "map/v1/fiducials",
                {tag: MapTag(pose, 0.1) for tag, pose in tags.items()},
            )
        m = FiducialRelocalization(live_frame="odom", solve_interval_s=0.0)
        built.append(m)
        published, detections = [], Subject()
        edges = {("odom", "base_link"): BODY, ("base_link", "camera"): MOUNT}
        m.relocalization_estimate = SimpleNamespace(publish=published.append)
        m.detections = SimpleNamespace(observable=lambda: detections)

        def lookup(parent, child, ts, *_, **__):
            return _at(edges[parent, child], ts) if (parent, child) in edges else None

        m._tf = SimpleNamespace(
            get=lookup,
            get_transform_search=lambda *args: [edge] if (edge := lookup(*args)) else None,
            dispose=lambda: None,
        )
        asyncio.run(m.handle_map_source(String(str(path))))
        return published, detections, edges

    yield start
    for m in built:
        m.dispose()


def test_detections_of_a_mapped_tag_become_an_estimate_of_where_the_map_is(started):
    published, detections, _ = started({"tag_25": TAG})
    for frame in range(20):
        detections.on_next(_detections("25", SEEN, 100.0 + frame / 30.0))

    # Nothing until the tag has been seen 15 times, then an estimate with every frame
    assert len(published) == 6
    estimate = published[-1]
    assert estimate.wrong_place_chance == 0.001
    odom_to_premap, covariance = read_pose(estimate.pose, "map/v1")
    assert odom_to_premap.frame_id == "odom"
    np.testing.assert_allclose(odom_to_premap.translation.to_numpy(), [2.0, 0.0, 0.0], atol=1e-6)
    assert 0.03 <= np.sqrt(covariance[0, 0]) < 0.06


def test_a_solve_that_raises_is_dropped_and_the_next_one_still_publishes(started, mocker):
    published, detections, _ = started({"tag_25": TAG})
    solve = FiducialRelocalizer.solve
    calls = []

    def first_raises(relocalizer):
        calls.append(relocalizer)
        if len(calls) == 1:
            raise np.linalg.LinAlgError("singular")
        return solve(relocalizer)

    mocker.patch.object(FiducialRelocalizer, "solve", first_raises)
    for frame in range(20):
        detections.on_next(_detections("25", SEEN, 100.0 + frame / 30.0))

    # As many estimates as when no solve raises
    assert len(published) == 6


def test_detections_with_no_tf_for_the_robot_at_their_stamp_give_no_estimate(started):
    published, detections, edges = started({"tag_25": TAG})
    del edges["odom", "base_link"]
    for frame in range(20):
        detections.on_next(_detections("25", SEEN, 100.0 + frame / 30.0))
    assert published == []


def test_a_premap_with_no_tags_leaves_the_module_idle(started):
    published, detections, _ = started({})
    for frame in range(20):
        detections.on_next(_detections("25", SEEN, 100.0 + frame / 30.0))
    assert published == []


def _at(edge, ts):
    return Transform(
        translation=edge.translation,
        rotation=edge.rotation,
        frame_id=edge.frame_id,
        child_frame_id=edge.child_frame_id,
        ts=ts,
    )


def test_a_tag_is_placed_when_the_cameras_mount_is_published_once_a_second():
    tf = MultiTBuffer()
    for i in range(5 * 60):
        tf.receive_transform(_at(BODY, 1000.0 + i / 60.0))
    for second in range(5):
        tf.receive_transform(_at(MOUNT, 1000.0 + second))
    placed = [
        sightings_of(
            _detections("25", SEEN, 1001.0 + frame / 30.0),
            tf,
            "odom",
            "base_link",
            tf_tolerance_s=0.05,
            mount_tf_tolerance_s=5.0,
            turn_span_s=0.1,
        )
        for frame in range(90)
    ]
    assert all(found is not None for found in placed)
    np.testing.assert_allclose(
        placed[0][0].live_to_tag.translation.to_numpy(),
        (ODOM_TO_MAP + TAG).translation.to_numpy(),
        atol=1e-9,
    )


@pytest.mark.parametrize("turn_deg_s, kept", [(5.0, True), (40.0, False)])
def test_sightings_are_timed_by_odometry_under_a_static_edge_and_dropped_in_fast_turns(
    tmp_path, turn_deg_s, kept
):
    with SqliteStore(path=str(tmp_path / "rec.db")) as store:
        static = [Transform(frame_id="world", child_frame_id="odom", ts=90.0), MOUNT]
        store.stream("tf_static", TFMessage).append(TFMessage(*static), ts=90.0)
        # Odometry at 60 Hz, turning steadily
        for i in range(240):
            ts = 98.0 + i / 60.0
            yaw = math.radians(turn_deg_s) * (ts - 98.0)
            odom = Transform(
                rotation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw)),
                frame_id="odom",
                child_frame_id="base_link",
                ts=ts,
            )
            store.stream("tf", TFMessage).append(TFMessage(odom), ts=ts)
        tf = StreamTF.from_store(store)
        found = sightings_of(
            _detections("25", SEEN, 100.0), tf, "world", "base_link", 0.05, 5.0, 0.1
        )

    assert found is not None
    np.testing.assert_allclose(found[0].turn_rate_deg_s, turn_deg_s, rtol=1e-6)
    relocalizer = FiducialRelocalizer({"tag_25": TAG}, FiducialConfig(max_turn_rate_deg_s=20.0))
    relocalizer.add(found[0])
    assert bool(relocalizer._sightings) is kept
