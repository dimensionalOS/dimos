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

from collections.abc import Iterator
import json
import math

import numpy as np
import pytest

from dimos.manipulation.grasping.grasp_generator_module import (
    GraspFloor,
    GraspGeneratorModule,
    _approach_angle,
    _clear_of_floor,
    _nearer_half_turn,
)
from dimos.manipulation.grasping.heuristic_grasp import HeuristicGraspModule
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header


def _tilted(tilt_deg: float, score: float = 1.0) -> GraspCandidate:
    """A grasp on the cup whose approach leans ``tilt_deg`` from straight down, towards +Y."""
    roll = -math.pi + math.radians(tilt_deg)
    return GraspCandidate(
        Pose(Vector3(0.1, 0.0, 0.2), Quaternion.from_euler(Vector3(roll, 0, 0))), score
    )


class FakeGenerator(GraspGeneratorModule):
    """Returns whatever grasps the test sets."""

    grasps: list[GraspCandidate]

    def propose_grasps(self, object_pointcloud: PointCloud2) -> GraspCandidateArray:
        return GraspCandidateArray(Header(1.0, object_pointcloud.frame_id), self.grasps)


def _cloud(points: list[list[float]]) -> PointCloud2:
    """An object's points, in the world frame."""
    return PointCloud2.from_numpy(
        np.asarray(points, dtype=np.float32).reshape((-1, 3)), frame_id="world", timestamp=1.0
    )


CUP = _cloud([[0.08, -0.02, 0.18], [0.12, 0.02, 0.22]])


@pytest.fixture
def generator() -> Iterator[FakeGenerator]:
    instance = FakeGenerator()
    yield instance
    instance.stop()


def test_a_straight_down_grasp_is_0_degrees_from_straight_down() -> None:
    heuristic = HeuristicGraspModule()
    cup = _cloud([[0.08, -0.02, 0.18], [0.12, 0.02, 0.22], [0.1, 0.0, 0.2]])
    try:
        down = heuristic._propose_for(cup, [0.0, 0.0, -1.0], 30.0, 3)
        up = heuristic._propose_for(cup, [0.0, 0.0, 1.0], 30.0, 3)
    finally:
        heuristic.stop()

    assert down["grasps"][0]["angle_deg"] == pytest.approx(0.0, abs=1e-6)
    assert up["grasps"] == []
    assert up["nearest_angle_deg"] == pytest.approx(180.0)


def test_the_approach_angle_is_measured_along_the_pick_motion() -> None:
    """For any tilt, the pre-grasp to grasp direction has an angle of 0 to the grasp's approach."""
    grasp = PoseStamped(
        frame_id="world",
        position=Vector3(0.1, 0.0, 0.2),
        orientation=Quaternion.from_euler(Vector3(-2.6, 0.4, 0.9)),
    )
    # The pre-grasp sits 0.1 m back along the gripper's -z.
    pregrasp = grasp.position + grasp.orientation.rotate_vector(Vector3(0.0, 0.0, -0.1))
    motion = (grasp.position - pregrasp).normalize()

    assert _approach_angle(grasp, motion) == pytest.approx(0.0, abs=1e-5)
    assert _approach_angle(grasp, -motion) == pytest.approx(180.0, abs=1e-5)


def test_the_cone_keeps_grasps_inside_the_angle_and_drops_the_rest(
    generator: FakeGenerator,
) -> None:
    generator.grasps = [_tilted(0.0, 0.9), _tilted(50.0, 0.8), _tilted(20.0, 0.7), _tilted(90.0)]

    # Not unit length: the direction is what counts.
    proposed = generator._propose_for(CUP, [0.0, 0.0, -2.0], 30.0, 3)

    assert [g["angle_deg"] for g in proposed["grasps"]] == pytest.approx([0.0, 20.0], abs=1e-6)
    assert [g["score"] for g in proposed["grasps"]] == [0.9, 0.7]
    assert (proposed["considered"], proposed["nearest_angle_deg"]) == (4, pytest.approx(0.0))


def test_the_best_scores_come_first_cut_to_the_limit(generator: FakeGenerator) -> None:
    generator.grasps = [_tilted(5.0, 0.2), _tilted(10.0, 0.9), _tilted(0.0, 0.6)]

    proposed = generator._propose_for(CUP, [0.0, 0.0, -1.0], 30.0, 2)

    assert [(g["rank"], g["score"]) for g in proposed["grasps"]] == [(0, 0.9), (1, 0.6)]
    first = proposed["grasps"][0]
    assert first["position"] == pytest.approx([0.1, 0.0, 0.2])
    assert first["orientation"] == pytest.approx(list(_tilted(10.0).pose.orientation.to_tuple()))
    assert first["generator"] == proposed["generator"] == "FakeGenerator"
    assert proposed["frame"] == "world"
    json.dumps(proposed)


def test_an_empty_cone_says_how_near_the_nearest_grasp_is(generator: FakeGenerator) -> None:
    generator.grasps = [_tilted(0.0), _tilted(40.0)]

    proposed = generator._propose_for(CUP, [0.0, 1.0, 0.0], 30.0, 3)

    assert proposed["grasps"] == []
    assert proposed["nearest_angle_deg"] == pytest.approx(50.0)
    assert proposed["considered"] == 2


def test_no_grasps_at_all_has_no_nearest_angle(generator: FakeGenerator) -> None:
    generator.grasps = []

    proposed = generator._propose_for(CUP, [0.0, 0.0, -1.0], 30.0, 3)

    assert (proposed["grasps"], proposed["nearest_angle_deg"], proposed["considered"]) == (
        [],
        None,
        0,
    )


def test_without_an_approach_every_grasp_counts(generator: FakeGenerator) -> None:
    generator.grasps = [_tilted(0.0), _tilted(90.0)]

    proposed = generator._propose_for(CUP, None, 30.0, 3)

    assert [g["angle_deg"] for g in proposed["grasps"]] == [0.0, 0.0]


def test_a_cloud_without_points_is_refused(generator: FakeGenerator) -> None:
    with pytest.raises(ValueError, match="no points"):
        generator._propose_for(_cloud([]), None, 30.0, 3)


@pytest.mark.parametrize(
    ("approach", "limit", "match"),
    [([0.0, 0.0, 0.0], 3, "approach must be a direction"), (None, 0, "limit")],
)
def test_bad_arguments_are_refused(
    generator: FakeGenerator, approach: list[float] | None, limit: int, match: str
) -> None:
    with pytest.raises(ValueError, match=match):
        generator._propose_for(CUP, approach, 30.0, limit)


# A gripper whose fingertips get 30 mm past the tool tip, with pads 80 mm apart, on a
# table at height 0.
FLOOR = GraspFloor(fingertip_reach=0.03, half_opening=0.04)


def _grasp(z: float, tilt_deg: float = 0.0) -> GraspCandidate:
    """A grasp at height ``z`` whose approach leans ``tilt_deg`` from straight down
    towards +Y, which also tips the axis the pads close along."""
    euler = Vector3(-math.pi + math.radians(tilt_deg), 0.0, 0.0)
    return GraspCandidate(Pose(Vector3(0.4, 0.0, z), Quaternion.from_euler(euler)), 0.7)


def test_a_grasp_that_would_put_the_fingertips_in_the_floor_is_raised() -> None:
    raised = _clear_of_floor(_grasp(0.02), FLOOR)

    # 5 mm of clearance under fingertips that reach 30 mm past the tool tip.
    assert raised.pose.position.to_tuple() == pytest.approx((0.4, 0.0, 0.035))
    assert raised.pose.orientation.to_tuple() == _grasp(0.02).pose.orientation.to_tuple()
    assert raised.score == 0.7


def test_a_grasp_clear_of_the_floor_is_kept_as_it_is() -> None:
    high = _grasp(0.2)

    assert _clear_of_floor(high, FLOOR) is high


def test_a_tilted_grasp_backs_out_along_its_approach() -> None:
    low = _grasp(0.03, tilt_deg=30.0)
    approach = low.pose.orientation.rotate_vector(Vector3(0.0, 0.0, 1.0))
    jaw = low.pose.orientation.rotate_vector(Vector3(0.0, 1.0, 0.0))

    raised = _clear_of_floor(low, FLOOR)

    moved = raised.pose.position - low.pose.position
    back = moved.length()
    assert back > 0.0
    # Back along the approach, by as much as lifts the lower pad to 5 mm over the floor.
    assert (moved.x, moved.y, moved.z) == pytest.approx(
        (-approach.x * back, -approach.y * back, -approach.z * back)
    )
    lowest = raised.pose.position.z + 0.03 * approach.z - 0.04 * abs(jaw.z)
    assert lowest == pytest.approx(0.005)


def test_a_grasp_from_the_side_is_not_moved() -> None:
    side = _grasp(0.01, tilt_deg=90.0)

    assert _clear_of_floor(side, FLOOR) is side


def test_a_generator_with_a_floor_proposes_grasps_clear_of_it() -> None:
    # Only the top of a 27 mm high box is seen: the table under it is not in the cloud.
    top = _cloud([[0.38, -0.03, 0.016], [0.42, 0.03, 0.028], [0.4, 0.0, 0.022]])
    plain = HeuristicGraspModule()
    floored = HeuristicGraspModule(floor={"fingertip_reach": 0.03})
    try:
        at_mid_height = plain._propose_for(top, None, 30.0, 1)["grasps"][0]["position"]
        clear = floored._propose_for(top, None, 30.0, 1)["grasps"][0]["position"]
    finally:
        plain.stop()
        floored.stop()

    assert at_mid_height[2] == pytest.approx(0.022, abs=0.002)
    assert clear == pytest.approx([at_mid_height[0], at_mid_height[1], 0.035])


def test_a_grasp_is_given_the_way_round_nearer_the_preferred_orientation() -> None:
    # Straight down, the tool's x along the world's -x.
    preferred = Quaternion(0.0, 1.0, 0.0, 0.0)
    # Straight down with the tool's x along the world's +x: half a turn away.
    far = GraspCandidate(
        Pose(Vector3(0.4, 0.1, 0.2), Quaternion.from_euler(Vector3(-math.pi, 0.0, 0.2))), 0.6
    )

    near = _nearer_half_turn(far, preferred)

    assert far.pose.orientation.angle_to(preferred) == pytest.approx(math.pi - 0.2)
    assert near.pose.orientation.angle_to(preferred) == pytest.approx(0.2)
    assert near.pose.position.to_tuple() == far.pose.position.to_tuple()
    assert near.score == 0.6
    # The same grasp: the approach is unchanged, and the pads close along the same line.
    for axis, sign in ((Vector3(0.0, 0.0, 1.0), 1.0), (Vector3(0.0, 1.0, 0.0), -1.0)):
        before = far.pose.orientation.rotate_vector(axis)
        after = near.pose.orientation.rotate_vector(axis)
        assert (after.x, after.y, after.z) == pytest.approx(
            (sign * before.x, sign * before.y, sign * before.z), abs=1e-9
        )
    assert _nearer_half_turn(near, preferred) is near


def test_a_generator_with_a_preferred_orientation_turns_its_grasps() -> None:
    cup = _cloud([[0.08, -0.02, 0.18], [0.12, 0.02, 0.22], [0.1, 0.0, 0.2]])
    turned = HeuristicGraspModule(preferred_orientation=(0.0, 1.0, 0.0, 0.0))
    try:
        grasp = turned._propose_for(cup, [0.0, 0.0, -1.0], 30.0, 1)["grasps"][0]
    finally:
        turned.stop()

    assert Quaternion(*grasp["orientation"]).angle_to(Quaternion(0.0, 1.0, 0.0, 0.0)) <= math.pi / 2
    assert grasp["angle_deg"] == pytest.approx(0.0, abs=1e-6)
