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
from numpy.typing import NDArray
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.teleop.webxr.three_point import POINT_NAMES, THREE_POINT_TIMEOUT, ThreePointReference


def point(name: str, capture: float) -> PoseStamped:
    return PoseStamped(ts=capture, frame_id=name, position=[0, 0, 0], orientation=[0, 0, 0, 1])


def test_partial_delivery_identifies_missing_channel_without_refreshing_complete_frame() -> None:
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


def test_completed_frame_reports_assembly_skew_and_gap_without_mixing_captures() -> None:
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


def test_duplicate_receipt_is_visible_but_cannot_extend_the_tracking_lease() -> None:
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


def test_invalid_pose_and_reference_reset_have_separate_diagnostics() -> None:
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


# FK poses use xyzw. SONIC consumes one flattened vector of wxyz quaternions.
ENTRY = np.array(
    [[0.3, 0.2, 0.1, 0, 0, 0, 1], [0.3, -0.2, 0.1, 0, 0, 0, 1], [0, 0, 0.4, 0, 0, 0, 1]]
)
STANDING = np.array([[-0.25, 1.2, -0.3], [0.25, 1.2, -0.3], [0, 1.6, 0]])


def capture(
    reference: ThreePointReference, now: float, positions: NDArray[np.float64], yaw: float = 0
) -> None:
    heading = Rotation.from_euler("y", yaw, degrees=True)
    for name, xyz in zip(POINT_NAMES, heading.apply(positions), strict=True):
        reference.pose(
            PoseStamped(
                ts=now, frame_id=name, position=xyz.tolist(), orientation=heading.as_quat().tolist()
            ),
            now,
        )


@pytest.mark.parametrize("yaw", [0, 90, 180, -90])
def test_hand_targets_follow_the_calibrated_heading_during_a_lean(yaw: float) -> None:
    reference = ThreePointReference(hand_scale=1, wrist_offsets=((0.1, 0, 0), (0.1, 0, 0)))
    capture(reference, 10, STANDING, yaw)
    reference.calibrate(ENTRY, 10)
    lean = STANDING.copy()
    lean[2] += [0, -0.05, -0.10]
    capture(reference, 10.02, lean, yaw)
    positions, orientations = reference.targets()
    np.testing.assert_allclose(
        positions.reshape(3, 3), [[0.40, 0.25, 0], [0.40, -0.25, 0], [0.10, 0, 0.35]], atol=1e-6
    )
    wrists = orientations.reshape(3, 4)[:2]
    np.testing.assert_allclose(wrists, [[1, 0, 0, 0]] * 2, atol=1e-6)
    torso = Rotation.from_quat(orientations[-4:], scalar_first=True)
    assert torso.as_rotvec()[1] == pytest.approx(np.arctan2(0.10, 0.35))


def test_entry_and_exit_blend_from_the_measured_pose_and_back() -> None:
    reference = ThreePointReference(entry_ramp_seconds=0.5, exit_ramp_seconds=0.5)
    assert not reference.begin_exit(0)
    with pytest.raises(ValueError, match="Need tracked head"):
        reference.calibrate(ENTRY, 0)
    capture(reference, 1, STANDING)
    with pytest.raises(ValueError, match="three finite"):
        reference.calibrate(ENTRY[:2], 1)
    reference.calibrate(ENTRY, 1)
    start, _ = reference.targets(1)
    np.testing.assert_allclose(start.reshape(3, 3), ENTRY[:, :3])
    mid, _ = reference.targets(1.25)
    capture(reference, 1.5, STANDING)
    end, _ = reference.targets(1.5)
    assert not np.allclose(end, start)
    np.testing.assert_allclose(mid, (start + end) / 2, atol=1e-6)
    assert reference.begin_exit(1.5)
    returning, _, done = reference.exit_targets(1.75)
    assert not done
    np.testing.assert_allclose(returning, mid)
    final, _, done = reference.exit_targets(2)
    assert done
    np.testing.assert_allclose(final, start)
    with pytest.raises(ValueError, match="not active"):
        reference.exit_targets(2.1)


def test_relocating_and_sitting_recenters_the_entire_reference() -> None:
    reference = ThreePointReference(entry_ramp_seconds=0)
    capture(reference, 1, STANDING)
    reference.calibrate(ENTRY, 1)
    standing, _ = reference.targets(1)
    seated = STANDING + np.array([-3.0, -0.55, 4.5])
    for tick in range(1, 201):
        now = 1 + tick * 0.02
        capture(reference, now, seated)
        targets, _ = reference.targets(now)
    np.testing.assert_allclose(targets, standing, atol=0.02)
