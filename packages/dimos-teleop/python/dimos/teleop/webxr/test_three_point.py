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

import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.teleop.webxr.three_point import POINT_NAMES, THREE_POINT_TIMEOUT, ThreePointReference


def point(name, capture):
    return PoseStamped(ts=capture, frame_id=name, position=[0, 0, 0], orientation=[0, 0, 0, 1])


def test_partial_delivery_identifies_missing_channel_without_refreshing_complete_frame():
    reference = ThreePointReference()
    for name in POINT_NAMES:
        reference.pose(point(name, 1000), 1.0)
    t_expire = 1.0 + THREE_POINT_TIMEOUT + 0.001
    reference.pose(point("head", 1001), t_expire - 0.011)
    reference.pose(point("left", 1001), t_expire - 0.006)

    assert not reference.fresh(t_expire)
    status = reference.status(t_expire)
    delivery = status["delivery"]
    assert delivery["received_messages"] == 5
    assert delivery["completed_frames"] == 1
    assert delivery["latest_pending_missing"] == ["right"]
    assert delivery["received_capture_time_s"] == {"left": 1001, "right": 1000, "head": 1001}
    assert delivery["receipt_age_ms"] == pytest.approx(
        {"head": 11, "left": 6, "right": (t_expire - 1.0) * 1000}
    )
    assert status["point_age_ms"] == pytest.approx(
        dict.fromkeys(POINT_NAMES, (t_expire - 1.0) * 1000)
    )


def test_completed_frame_reports_assembly_skew_and_gap_without_mixing_captures():
    reference = ThreePointReference()
    for name in POINT_NAMES:
        reference.pose(point(name, 1000), 1.0)
    t_mid = 1.0 + THREE_POINT_TIMEOUT + 0.04
    reference.pose(point("right", 1002), t_mid)
    reference.pose(point("left", 1001), t_mid + 0.01)
    reference.pose(point("head", 1001), t_mid + 0.02)
    assert not reference.fresh(t_mid + 0.02)
    reference.pose(point("right", 1001), t_mid + 0.03)

    assert reference.fresh(t_mid + 0.03)
    delivery = reference.status(t_mid + 0.03)["delivery"]
    assert delivery["completed_frames"] == 2
    assert delivery["last_assembly_ms"] == pytest.approx(20)
    assert delivery["max_complete_gap_ms"] == pytest.approx((t_mid + 0.03 - 1.0) * 1000)
    assert delivery["latest_pending_capture_time_s"] == 1002
    assert delivery["latest_pending_missing"] == ["left", "head"]


def test_duplicate_receipt_is_visible_but_cannot_extend_the_tracking_lease():
    reference = ThreePointReference()
    for name in POINT_NAMES:
        reference.pose(point(name, 1000), 1.0)
    t_expire = 1.0 + THREE_POINT_TIMEOUT + 0.001
    reference.pose(point("head", 1000), t_expire - 0.011)

    assert not reference.fresh(t_expire)
    delivery = reference.status(t_expire)["delivery"]
    assert delivery["ignored_old_messages"] == 1
    assert delivery["receipt_age_ms"]["head"] == pytest.approx(11)
    assert reference.status(t_expire)["point_age_ms"]["head"] == pytest.approx(
        (t_expire - 1.0) * 1000
    )


def test_invalid_pose_and_reference_reset_have_separate_diagnostics():
    reference = ThreePointReference()
    pose = point("left", 1000)
    pose.position.x = float("nan")
    reference.pose(pose, 1.0)
    assert reference.status(1.0)["delivery"]["invalid_poses"] == 1
    assert not reference.fresh(1.0)

    reference.reset()

    delivery = reference.status(2.0)["delivery"]
    assert delivery["received_messages"] == 0
    assert delivery["invalid_poses"] == 0
    assert delivery["receipt_age_ms"] == {}
