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

from dimos.mapping.relocalization.fusion import (
    Estimate,
    EstimateFusion,
    FusionConfig,
    MapFix,
    Outcome,
    pose_message,
    read_pose,
    seen_from,
)
from dimos.msgs.geometry_msgs.Transform import Transform

ROBOT = np.zeros(3)


def _pose(x, yaw_deg=0.0, pitch_deg=0.0):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("zy", [yaw_deg, pitch_deg], degrees=True).as_matrix()
    pose[0, 3] = x
    return pose


def _estimate(stamp, x, sigma_m, yaw_deg=0.0, sigma_deg=1.0, wrong_place_chance=0.1, pitch_deg=0.0):
    variances = [sigma_m**2] * 3 + [math.radians(sigma_deg) ** 2] * 3
    return Estimate(stamp, _pose(x, yaw_deg, pitch_deg), np.diag(variances), wrong_place_chance)


def _pitch_deg(pose):
    return float(Rotation.from_matrix(pose[:3, :3]).as_euler("zyx", degrees=True)[1])


def test_the_tighter_estimate_wins_and_the_fix_is_never_tighter_than_it():
    fusion = EstimateFusion(FusionConfig())
    assert fusion.add(_estimate(0.0, 0.0, sigma_m=0.03), ROBOT) is Outcome.FIRST
    # A looser estimate nearby leaves a tight fix where it is
    assert fusion.add(_estimate(1.0, 0.08, sigma_m=0.10), ROBOT) is Outcome.FUSED
    assert abs(fusion.fix.pose[0, 3]) < 0.01
    # Repeats of the same estimate do not tighten the fix past it
    for stamp in range(2, 30):
        fusion.add(_estimate(float(stamp), 0.0, sigma_m=0.03), ROBOT)
    assert math.sqrt(fusion.fix.covariance[0, 0]) >= 0.03 - 1e-9
    # A minute later drift has loosened the fix, so the same looser estimate moves it
    fusion.add(_estimate(600.0, 0.2, sigma_m=0.10), ROBOT)
    assert fusion.fix.pose[0, 3] > 0.15


def test_the_fix_holds_the_roll_and_pitch_of_its_estimates():
    fusion = EstimateFusion(FusionConfig())
    fusion.add(_estimate(0.0, 0.0, sigma_m=0.03, sigma_deg=0.2, pitch_deg=1.0), ROBOT)
    assert math.isclose(_pitch_deg(fusion.fix.pose), 1.0)
    # An estimate as sure with twice the pitch moves the fix's pitch toward it
    assert (
        fusion.add(_estimate(1.0, 0.0, sigma_m=0.03, sigma_deg=0.2, pitch_deg=2.0), ROBOT)
        is Outcome.FUSED
    )
    assert 1.0 < _pitch_deg(fusion.fix.pose) < 2.0


def test_of_two_that_disagree_the_one_less_likely_to_be_in_the_wrong_place_is_kept():
    fusion = EstimateFusion(FusionConfig())
    fusion.add(_estimate(0.0, 3.6, sigma_m=0.05, yaw_deg=25.0, wrong_place_chance=0.1), ROBOT)
    # A source that names its place replaces a fix that may be in the wrong one, at once
    sure = _estimate(1.0, 0.0, sigma_m=0.03, wrong_place_chance=0.001)
    assert fusion.add(sure, ROBOT) is Outcome.REPLACED
    assert abs(fusion.fix.pose[0, 3]) < 1e-9
    # ... and the other way round the fix stays, however often the less sure source repeats itself
    for stamp in (2.0, 3.0, 4.0):
        unsure = _estimate(stamp, 3.6, sigma_m=0.05, yaw_deg=25.0, wrong_place_chance=0.1)
        assert fusion.add(unsure, ROBOT) is Outcome.REJECTED
    # Agreeing with it, the less sure source is fused and the fix stays as trusted as it was
    assert (
        fusion.add(_estimate(5.0, 0.02, sigma_m=0.05, wrong_place_chance=0.1), ROBOT)
        is Outcome.FUSED
    )
    assert fusion.fix.wrong_place_chance == 0.001


def test_between_equally_trusted_a_far_estimate_is_rejected_until_enough_of_them_agree():
    fusion = EstimateFusion(FusionConfig(reset_after=3, reset_within_s=10.0))
    fusion.add(_estimate(0.0, 0.0, sigma_m=0.03), ROBOT)
    assert fusion.add(_estimate(1.0, 3.6, sigma_m=0.03, yaw_deg=25.0), ROBOT) is Outcome.REJECTED
    # One that disagrees with the first far one does not count toward a reset
    assert fusion.add(_estimate(2.0, -5.0, sigma_m=0.03), ROBOT) is Outcome.REJECTED
    assert fusion.add(_estimate(3.0, 3.61, sigma_m=0.03, yaw_deg=25.0), ROBOT) is Outcome.REJECTED
    assert fusion.add(_estimate(4.0, 3.6, sigma_m=0.03, yaw_deg=25.0), ROBOT) is Outcome.REPLACED
    assert abs(fusion.fix.pose[0, 3] - 3.6) < 1e-9


def test_a_vote_counts_only_when_as_trusted_as_the_fix_and_close_in_time():
    fusion = EstimateFusion(FusionConfig())
    fusion.add(_estimate(0.0, 0.0, sigma_m=0.05, wrong_place_chance=0.1), ROBOT)
    # A lidar estimate elsewhere is rejected and waits as a vote
    elsewhere = _estimate(1.0, 5.0, sigma_m=0.05, wrong_place_chance=0.1)
    assert fusion.add(elsewhere, ROBOT) is Outcome.REJECTED
    # A tag estimate that agrees with the fix makes the fix as trusted as a tag
    assert fusion.add(_estimate(2.0, 0.0, sigma_m=0.03, wrong_place_chance=0.001), ROBOT) is (
        Outcome.FUSED
    )
    # One tag estimate elsewhere is then one vote, since the lidar vote is less trusted than the fix
    tag_elsewhere = _estimate(3.0, 5.0, sigma_m=0.03, wrong_place_chance=0.001)
    assert fusion.add(tag_elsewhere, ROBOT) is Outcome.REJECTED

    fusion = EstimateFusion(FusionConfig())
    fusion.add(_estimate(100.0, 0.0, sigma_m=0.05), ROBOT)
    assert fusion.add(_estimate(100.0, 5.0, sigma_m=0.05), ROBOT) is Outcome.REJECTED
    # A late estimate stamped long before that vote is outside its window
    assert fusion.add(_estimate(50.0, 5.0, sigma_m=0.05), ROBOT) is Outcome.REJECTED
    assert abs(fusion.fix.pose[0, 3]) < 0.01


def test_turn_uncertainty_at_the_robot_becomes_position_uncertainty_far_from_it():
    """A covariance given at the robot, 10 m along x from the frame's origin, seen from that origin."""
    at_robot = np.diag([0.01**2] * 3 + [math.radians(1.0) ** 2] * 3)
    robot = np.eye(4)
    robot[0, 3] = 10.0
    at_origin = seen_from(at_robot, robot)
    lever = math.hypot(0.01, 10.0 * math.radians(1.0))
    # Yaw swings y and pitch swings z, neither moves x
    assert math.isclose(math.sqrt(at_origin[1, 1]), lever)
    assert math.isclose(math.sqrt(at_origin[2, 2]), lever)
    assert math.isclose(at_origin[0, 0], 0.01**2)


def test_a_pose_and_its_covariance_survive_the_message():
    covariance = np.diag([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    pose = _pose(1.0, yaw_deg=30.0, pitch_deg=5.0)
    map_in_odom = Transform.from_matrix(pose, frame_id="odom", child_frame_id="map", ts=7.0)
    got, got_covariance = read_pose(pose_message(MapFix(map_in_odom, covariance)), "map")
    assert (got.frame_id, got.child_frame_id, got.ts) == ("odom", "map", 7.0)
    assert np.allclose(got.to_matrix(), pose)
    assert np.allclose(got_covariance, covariance)
