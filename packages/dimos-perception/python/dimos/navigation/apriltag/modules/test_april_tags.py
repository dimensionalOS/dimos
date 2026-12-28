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

"""AprilTags publishes each frame's raw detections, and a sighting as a body-frame LocationConstraint that it supersedes
under the same instance id."""

from __future__ import annotations

from unittest.mock import PropertyMock, patch

import pytest

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.gsc_msgs.LocationConstraint import LocationConstraint
from dimos.msgs.raw.vision_msgs.BoundingBox3D import BoundingBox3D
from dimos.msgs.std_msgs.Header import Header
from dimos.msgs.vision_msgs.Detection3D import Detection3D
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.navigation.apriltag.modules.april_tags import AprilTags
from dimos.navigation.apriltag.sighting_clusterer import SightingClusteringConfig
from dimos.protocol.tf.tf import MultiTBuffer


def detections(ts, x):
    detection = Detection3D()
    detection.id = "13"
    detection.bbox = BoundingBox3D(
        center=Pose(position=Vector3(x, 0.0, 0.0), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
        size=Vector3(0.1, 0.1, 0.0),
    )
    return Detection3DArray(header=Header(ts, "odom"), detections=[detection], detections_length=1)


def test_raw_detections_and_a_republished_sighting_keeps_its_instance_id():
    module = AprilTags(
        marker_length_m=0.1,
        camera_frame="",
        clustering=SightingClusteringConfig(
            min_inliers=2, huber_delta_m=0.5, republish_shift_m=0.02
        ),
    )
    published, raw = [], []
    unsubscribe = module.landmark_factor.subscribe(published.append)
    unsubscribe_raw = module.detections.subscribe(raw.append)
    tf = MultiTBuffer()
    tfbuffer = patch.object(AprilTags, "tfbuffer", new_callable=PropertyMock, return_value=tf)
    tfbuffer.start()
    try:
        for ts in (10.0, 10.5, 11.0, 11.5, 12.0):
            # the body sits 1 m along odom x
            tf.receive_transform(
                Transform(
                    translation=Vector3(1.0, 0.0, 0.0),
                    rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
                    frame_id="odom",
                    child_frame_id="base_link",
                    ts=ts,
                )
            )
        module._on_frame(detections(10.0, 3.0))
        module._on_frame(detections(10.5, 3.0))
        for ts in (11.0, 11.5, 12.0):
            module._on_frame(detections(ts, 3.2))
        assert len(raw) == 5
        assert len(published) >= 2
        assert {constraint.constraint_instance_id for constraint in published} == {"apriltag/13#0"}
        first, newest = published[0], published[-1]
        assert first.to_id == "apriltag/13"
        assert first.frame_id == "base_link"
        assert first.pose.position.x == pytest.approx(2.0)
        assert newest.pose.position.x == pytest.approx(2.2)
        # rotation unknown (a point sighting), position 5 cm
        assert newest.covariance[0] == -1.0
        assert newest.covariance[21] == pytest.approx(0.0025)
        decoded = LocationConstraint.lcm_decode(newest.lcm_encode())
        assert decoded.constraint_instance_id == "apriltag/13#0"
        # no inlier probability configured: unset, so GSC uses its own default
        assert decoded.inlier_probability == 0.0
    finally:
        tfbuffer.stop()
        for stop in (unsubscribe, unsubscribe_raw):
            if callable(stop):
                stop()
        module.stop()
