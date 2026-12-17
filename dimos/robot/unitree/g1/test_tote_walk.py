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

"""Regressions for loaded walking, rigid corrections and the release gate."""

from dataclasses import replace
from typing import Literal

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.manipulation import (
    COUNTER_DURATION,
    ObjectObservation,
    PoseStage,
    ProgramExecution,
    ReferenceUpdate,
)
from dimos.robot.unitree.g1.motion_reference import KeypointPoses
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteFeedback,
    ToteProgram,
    tote_stages,
)
from dimos.robot.unitree.g1.tote_walk import PickupSteps, SupportPreview, ToteWalk


@pytest.fixture
def pickup() -> KeypointPoses:
    return KeypointPoses(
        np.array(
            [
                [-0.02, 0.1, 0.77],
                [-0.01, 0.08, 0.81],
                [0.004, 0.23, 0.035],
                [-0.03, -0.03, 0.035],
                [-0.39, -0.03, 1.07],
                [-0.37, 0.14, 1.08],
            ]
        ),
        Rotation.from_euler(
            "zy", [[180, 0], [179, 0], [173, 0], [189, 0], [180, -46], [180, -44]], degrees=True
        ).as_quat(scalar_first=True),
    )


def test_stance_is_stationary_during_every_swing_and_wrists_are_rigid(
    pickup: KeypointPoses,
) -> None:
    walk = ToteWalk()
    path = walk.reference(pickup, np.array([-0.91, 2.095]))
    np.testing.assert_allclose(path.positions[0], pickup.positions, atol=1e-12)
    ankles = path.positions[:, 2:4]
    moving = np.linalg.norm(np.diff(ankles, axis=0), axis=-1) > 1e-7
    assert np.max(moving.sum(axis=1)) == 1
    assert np.all(ankles[:, :, 2].max(axis=0) > 0.13)
    # The two feet have slightly different touchdown headings on the final turn.
    np.testing.assert_allclose(ankles[-1, :, :2].mean(axis=0), [-0.91, 2.095], atol=0.001)
    left = Rotation.from_quat(path.orientations[:, 4].copy(), scalar_first=True)
    right = Rotation.from_quat(path.orientations[:, 5].copy(), scalar_first=True)
    separation = left.inv().apply(path.positions[:, 5] - path.positions[:, 4])
    np.testing.assert_allclose(np.diff(separation, axis=0), 0.0, atol=1e-12)
    relative = (left.inv() * right).as_matrix()
    np.testing.assert_allclose(np.diff(relative, axis=0), 0.0, atol=1e-12)
    assert path.duration == walk.duration
    lookahead = path.window(path.duration - 0.04, [0, 2, 4, 6, 8])
    assert lookahead.mode == "five_point"
    np.testing.assert_allclose(lookahead.positions, path.positions[[-3, -1, -1, -1, -1]])


@pytest.mark.parametrize("reach", [0.435, 0.45, 0.465, 0.5])
def test_arrival_stance_is_measured_from_the_landing(pickup: KeypointPoses, reach: float) -> None:
    walk = ToteWalk(landing_reach_m=reach)
    landing = np.array([-0.84, 2.60, 0.902])
    stance = walk.stance_at(landing)
    path = walk.reference(pickup, stance)
    feet = path.positions[-1, 2:4, :2].mean(axis=0)
    np.testing.assert_allclose(landing[:2] - feet, [0, reach], atol=0.001)
    np.testing.assert_allclose(walk.route(stance)[0], walk.approach[0])


def test_departure_clearance_changes_only_the_initial_pair(pickup: KeypointPoses) -> None:
    views = [
        ToteWalk(departure_swing_height=h, smoothing_seconds=0.07).reference(
            pickup, np.array([-0.91, 2.095])
        )
        for h in (0.145, 0.115)
    ]
    delta = views[0].positions - views[1].positions
    assert np.max(delta[:, 2, 2]) == pytest.approx(0.03, abs=0.001)
    assert np.max(delta[:, 3, 2]) == pytest.approx(0.03, abs=0.001)
    assert np.allclose(delta[np.argmax(delta[:, 3, 2]) + 15 :], 0)
    assert np.allclose(delta[:, [0, 1, 4, 5]], 0)
    assert np.allclose(delta[:, :, :2], 0)


def test_wrong_entry_never_generates_a_path(pickup: KeypointPoses) -> None:
    pickup.positions[2, 2] += 0.06
    with pytest.raises(ValueError, match="pickup stance"):
        ToteWalk().reference(pickup, np.array([-0.91, 2.095]))
    with pytest.raises(ValueError, match="contact feedback"):
        ToteCandidate(walk=ToteWalk())


def test_walking_phase_requires_lift_and_stops_on_lost_grip(pickup: KeypointPoses) -> None:
    walk = ToteWalk()
    candidate = ToteCandidate(walk=walk, feedback=ToteFeedback())
    source = np.array([[-0.47, 0.08, 0.721]])
    stages = tote_stages(
        candidate,
        pickup,
        KeypointPoses(source, np.array([[1.0, 0, 0, 0]])),
        np.array([-0.91, 2.56, 0.9125]) - source[0],
        destination_orientation=Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True),
    )
    program = ToteProgram(candidate, stages[5:], object_position=tuple(source[0]))
    wrists = KeypointPoses(pickup.positions[4:], pickup.orientations[4:])
    obs = ObjectObservation(0, tuple(source[0]), (5, 6), 4, 0, (1, 0, 0, 0))
    program.step(0, wrists, settled=True, observation=obs)
    assert program.step(3.6, wrists, settled=True, observation=replace(obs, time=3.6)) is None
    assert program.phase == "lift"
    obs = replace(obs, time=3.7, support_force=0, clearance=0.1)
    result = program.step(3.7, wrists, settled=True, observation=obs)
    assert result is not None and result.walk == walk
    assert program.phase == "walk" and program.opening == 0
    lost = replace(obs, time=4, finger_forces=(8, 0))
    program.step(4, wrists, settled=True, observation=lost)
    with pytest.raises(ValueError, match="Lost bilateral grasp"):
        program.step(4.2, wrists, settled=True, observation=replace(lost, time=4.2))
    assert program.phase == "walk" and program.opening == 0


def test_rigid_correction_uses_object_even_when_wrist_error_is_zero(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(feedback=ToteFeedback(), feedback_gain=0.7, max_corrections=2)
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    object_goal = KeypointPoses(np.array([[-0.47, 0.08, 0.80]]), np.array([[1.0, 0, 0, 0]]))
    stage = PoseStage("carry", target, 1.0, 0, object_goal)
    program = ToteProgram(candidate, (stage,), object_position=(-0.47, 0.08, 0.72))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    obs = ObjectObservation(
        0,
        (-0.49, 0.08, 0.8),
        (10, 10),
        0,
        0.08,
        tuple(Rotation.from_euler("z", 0.10).as_quat(scalar_first=True)),
    )
    program.step(0, wrists, settled=True, observation=obs)
    update = program.step(1.4, wrists, settled=True, observation=replace(obs, time=1.4))
    assert update is not None and update.correction
    rel = target.positions[:2] - object_goal.positions
    expected = (
        object_goal.positions + np.array([0.014, 0, 0]) + Rotation.from_euler("z", -0.07).apply(rel)
    )
    np.testing.assert_allclose(update.target.positions[:2], expected)
    np.testing.assert_array_equal(update.target.positions[2], target.positions[2])


def test_support_in_wrong_place_does_not_open_grippers(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(feedback=ToteFeedback())
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    obj = KeypointPoses(np.zeros((1, 3)), np.array([[1.0, 0, 0, 0]]))
    stages = (PoseStage("place", target, 1.0, 0, obj), PoseStage("release", target, 1.0, 1))
    program = ToteProgram(candidate, stages, object_position=(0, 0, 0))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    obs = ObjectObservation(0, (0.04, 0, 0), (9, 9), 9, 0.2, (1, 0, 0, 0))
    program.step(0, wrists, settled=True, observation=obs)
    assert program.step(1.6, wrists, settled=True, observation=replace(obs, time=1.6)) is None
    assert program.opening == 0
    program.step(
        1.7, wrists, settled=True, observation=replace(obs, time=1.7, object_position=(0, 0, 0))
    )
    assert program.opening == 1


def test_predicted_descent_aims_both_wrists_and_preserves_the_physical_goal(
    pickup: KeypointPoses,
) -> None:
    walk = ToteWalk(hover_clearance=0.08, descent_drift_per_m=(0.2, 0.6))
    candidate = ToteCandidate(walk=walk, feedback=ToteFeedback(), persistent_feedback=True)
    identity = np.array([[1.0, 0, 0, 0]])
    hover = KeypointPoses(np.array([[0.0, 0.0, 0.08]]), identity)
    destination = KeypointPoses(np.zeros((1, 3)), identity)
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    above = KeypointPoses(target.positions.copy(), target.orientations)
    above.positions[:2, 2] += 0.08
    stages = (
        PoseStage("carry", above, 1, 0, hover),
        PoseStage("place", target, 2, 0, destination),
        PoseStage("release", target, 2, 1),
    )
    program = ToteProgram(candidate, stages, object_position=(0, 0, 0))
    wrists = KeypointPoses(above.positions[:2], above.orientations[:2])
    sample = ObjectObservation(0, (-0.01, -0.02, 0.08), (18, 16), 0, 0.2, (1.0, 0, 0, 0))
    program.step(0, wrists, settled=True, observation=sample)
    placing = program.step(1.6, wrists, settled=True, observation=replace(sample, time=1.6))
    assert placing is not None and program.phase == "place"
    np.testing.assert_allclose(
        placing.target.positions - target.positions,
        np.array([[-0.006, -0.028, 0], [-0.006, -0.028, 0], [0, 0, 0]]),
        atol=1e-10,
    )
    np.testing.assert_array_equal(destination.positions, 0)
    # The correction belongs only to the reference, so it cannot make a
    # supported tote at the compensated location pass the release gate.
    wrong = replace(sample, time=4.2, support_force=5, object_position=(-0.006, -0.028, 0.0))
    assert program.step(4.2, wrists, settled=True, observation=wrong) is None
    assert program.opening == 0
    release = program.step(
        4.3, wrists, settled=True, observation=replace(wrong, time=4.3, object_position=(0, 0, 0))
    )
    assert release is not None and program.opening == 1
    np.testing.assert_allclose(release.target.positions, placing.target.positions)


def test_descent_outside_measured_range_is_rejected() -> None:
    with pytest.raises(ValueError, match="lateral drift"):
        ToteWalk(descent_drift_per_m=(0.9, 0.9))
    walk = ToteWalk(hover_clearance=0.08, descent_drift_per_m=(0.0, 1.0))
    with pytest.raises(ValueError, match="measured hover"):
        walk.descent_correction(np.array([0.0, 0.0, -0.16]))
    with pytest.raises(ValueError, match="8 cm"):
        walk.descent_correction(np.array([0.0, -0.02, -0.08]))
    with pytest.raises(ValueError, match="retain"):
        ToteCandidate(walk=walk, feedback=ToteFeedback())


@pytest.mark.parametrize(("offset", "reach"), [(0.01, 0.008), (-0.01, -0.008), (0.06, 0.035)])
def test_observed_hover_adjusts_bounded_torso_reach_through_descent(
    pickup: KeypointPoses, offset: float, reach: float
) -> None:
    candidate = ToteCandidate(
        walk=ToteWalk(torso_position_gain=0.8),
        feedback=ToteFeedback(),
        feedback_gain=1,
        max_corrections=1,
        persistent_feedback=True,
        max_offset=0.1,
    )
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    goal = KeypointPoses(np.array([[-0.38, 0.0, 0.92]]), np.array([[1.0, 0, 0, 0]]))
    stages = (
        PoseStage("carry", target, 1, 0, goal),
        PoseStage("place", target, 2, 0, goal),
    )
    program = ToteProgram(candidate, stages, object_position=tuple(goal.positions[0]))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    sample = ObjectObservation(0, (-0.38, -offset, 0.92), (16, 18), 0, 0.2, (1.0, 0, 0, 0))
    program.step(0, wrists, settled=True, observation=sample)
    corrected = program.step(1.4, wrists, settled=True, observation=replace(sample, time=1.4))
    assert corrected is not None
    expected = target.positions[2] + [0, reach, 0]
    np.testing.assert_allclose(corrected.target.positions[2], expected)
    np.testing.assert_allclose(
        corrected.target.positions[:2] - target.positions[:2], [[0, offset, 0]] * 2
    )
    aligned = replace(sample, time=3.0, object_position=tuple(goal.positions[0]))
    descent = program.step(3.0, wrists, settled=True, observation=aligned)
    assert descent is not None and program.phase == "place"
    np.testing.assert_allclose(descent.target.positions[2], expected)


def test_torso_shares_only_the_bounded_yaw_of_the_grasp_correction(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(
        walk=ToteWalk(torso_yaw_gain=0.8),
        feedback=ToteFeedback(),
        feedback_gain=1,
        max_corrections=1,
        persistent_feedback=True,
        max_angle_offset=0.4,
    )
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    obj = KeypointPoses(np.array([[-0.38, 0.0, 0.92]]), np.array([[1.0, 0, 0, 0]]))
    stage = PoseStage("carry", target, 1, 0, obj)
    program = ToteProgram(candidate, (stage,), object_position=tuple(obj.positions[0]))
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    sample = ObjectObservation(
        0,
        tuple(obj.positions[0]),
        (16, 18),
        0,
        0.2,
        tuple(Rotation.from_euler("z", 0.23).as_quat(scalar_first=True)),
    )
    program.step(0, wrists, settled=True, observation=sample)
    result = program.step(1.4, wrists, settled=True, observation=replace(sample, time=1.4))
    assert result is not None
    rotation = (
        Rotation.from_quat(result.target.orientations, scalar_first=True)
        * Rotation.from_quat(target.orientations, scalar_first=True).inv()
    )
    np.testing.assert_allclose(rotation.as_rotvec()[:, 2], [-0.23, -0.23, -0.15], atol=1e-10)
    np.testing.assert_allclose(rotation.as_rotvec()[:, :2], 0.0, atol=1e-10)


@pytest.mark.parametrize(
    ("problem", "message"),
    [
        ("missing", "fresh object/contact"),
        ("stale", "fresh object/contact"),
        ("future", "fresh object/contact"),
        ("orientation", "object orientation"),
        ("force", "Invalid object/contact"),
        ("displaced", "Object moved"),
    ],
)
def test_feedback_execution_cancels_and_cannot_restart_without_a_new_program(
    pickup: KeypointPoses, problem: str, message: str
) -> None:
    target = KeypointPoses(pickup.positions[[4, 5, 1]], pickup.orientations[[4, 5, 1]])
    candidate = ToteCandidate(walk=ToteWalk(), feedback=ToteFeedback())
    source = (-0.47, 0.08, 0.72)
    stage = PoseStage("raise", target, 4, 1)
    program = ToteProgram(candidate, (stage,), object_position=source)
    execution = ProgramExecution(
        program, "episode", 10.0, "test", maximum_duration=COUNTER_DURATION
    )
    first = ObjectObservation(10.0, source, (0, 0), 8.3, 0, (1, 0, 0, 0))
    execution.observation = first
    assert execution.advance(10, pickup) is not None
    execution.observation = {
        "missing": None,
        "stale": replace(first, time=9.9),
        "future": replace(first, time=10.05),
        "orientation": replace(first, object_orientation=None),
        "force": replace(first, finger_forces=(0, float("nan"))),
        "displaced": replace(first, object_position=(-0.51, 0.08, 0.72)),
    }[problem]
    assert execution.advance(10.02, pickup) is None
    assert execution.state == "cancelled" and message in (execution.reason or "")
    execution.observation = replace(first, time=10.04)
    assert execution.advance(10.04, pickup) is None
    assert not execution.running and not execution.corrected
    assert execution.status(15)["elapsed_s"] == pytest.approx(0.02)
    assert execution.status(15)["physical_success"] is None


def test_withdraw_both_wrists_only_while_opening_after_counter_contact(
    pickup: KeypointPoses,
) -> None:
    shift = (-0.015, 0.0, 0.06)
    walk = ToteWalk(release_offset=shift)
    candidate = ToteCandidate(
        walk=walk, feedback=ToteFeedback(), release_seconds=1.4, persistent_feedback=True
    )
    source = np.array([[-0.47, 0.08, 0.721]])
    destination = np.array([-0.91, 2.56, 0.9125])
    rotation = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    stages = tote_stages(
        candidate,
        pickup,
        KeypointPoses(source, np.array([[1.0, 0, 0, 0]])),
        destination - source[0],
        destination_orientation=rotation,
    )
    place, release, retract, settle = stages[-4:]
    assert place.object_goal is not None
    np.testing.assert_allclose(place.object_goal.positions[0], destination)
    assert release.object_goal is None and release.duration == 1.4
    np.testing.assert_allclose(
        release.target.positions - place.target.positions, np.asarray([shift, shift, (0, 0, 0)])
    )
    np.testing.assert_array_equal(release.target.orientations, place.target.orientations)
    np.testing.assert_allclose(
        retract.target.positions - place.target.positions,
        np.array([[0, 0, 0.15], [0, 0, 0.15], [0, 0, 0]]),
    )
    np.testing.assert_array_equal(settle.target.positions, retract.target.positions)
    program = ToteProgram(candidate, stages[-4:], object_position=tuple(source[0]))
    wrists = KeypointPoses(place.target.positions[:2], place.target.orientations[:2])
    sample = ObjectObservation(0, tuple(destination), (14, 14), 0.0, 0.2, tuple(rotation))
    program.step(0, wrists, settled=True, observation=sample)
    assert program.step(2.6, wrists, settled=True, observation=replace(sample, time=2.6)) is None
    assert program.phase == "place" and program.opening == 0
    update = program.step(
        2.7, wrists, settled=True, observation=replace(sample, time=2.7, support_force=7)
    )
    assert update is not None and program.opening == 1
    np.testing.assert_array_equal(update.target.positions, release.target.positions)


@pytest.mark.parametrize("offset", [(0, 0, 0.10), (0, 0, -0.01), (0.03, 0.03, 0.08)])
def test_release_cannot_drag_the_tote(offset: tuple[float, float, float]) -> None:
    with pytest.raises(ValueError, match="Withdraw"):
        ToteWalk(release_offset=offset)


def test_centerline_smoothing_reduces_reference_jerk_without_changing_footsteps(
    pickup: KeypointPoses,
) -> None:
    end = np.array([-0.91, 2.095])
    old = ToteWalk().reference(pickup, end)
    smooth = ToteWalk(smoothing_seconds=0.07).reference(pickup, end)
    # Swing height follows the smoother arc. Footprints and stance do not move.
    np.testing.assert_array_equal(old.positions[:, 2:4, :2], smooth.positions[:, 2:4, :2])
    stance = old.positions[:, 2:4, 2] <= 0.035 + 1e-10
    np.testing.assert_allclose(
        old.positions[:, 2:4, 2][stance], smooth.positions[:, 2:4, 2][stance], atol=1e-10
    )
    np.testing.assert_array_equal(old.orientations[:, 2:4], smooth.orientations[:, 2:4])
    np.testing.assert_allclose(smooth.positions[[0, -1]], old.positions[[0, -1]], atol=1e-10)
    before = np.linalg.norm(np.diff(old.positions[:, 1], n=3, axis=0), axis=1)
    after = np.linalg.norm(np.diff(smooth.positions[:, 1], n=3, axis=0), axis=1)
    assert np.max(after) < 0.2 * np.max(before)


def test_bounded_route_adds_a_pair_of_steps(pickup: KeypointPoses) -> None:
    route = ToteWalk().approach
    points = np.linspace(route[1], route[2], 4)
    expanded = (*route[:2], tuple(points[1]), tuple(points[2]), *route[2:])
    walk = ToteWalk(approach=expanded, step_seconds=0.54)
    path = walk.reference(pickup, np.array([-0.91, 2.095]))
    assert path.duration == pytest.approx(ToteWalk(step_seconds=0.54).duration + 1.08, abs=0.02001)
    assert (
        np.max(
            (np.linalg.norm(np.diff(path.positions[:, 2:4], axis=0), axis=-1) > 1e-7).sum(axis=1)
        )
        == 1
    )
    for invalid in [
        route[:-1],
        (*route[:2], route[1], *route[3:]),
        ((-0.4, 0.3, 180.0), *route[1:]),
    ]:
        with pytest.raises(ValueError, match="Invalid stance"):
            ToteWalk(approach=invalid)


def test_new_destination_changes_arrival_only_after_clearing_source() -> None:
    walk = ToteWalk(departure_steps=6)
    baseline = np.asarray(walk.approach)
    delta = np.array([0.06, 0.045])
    route = walk.route(np.asarray(walk.stance_xy_m) + delta)
    np.testing.assert_array_equal(route[:6], baseline[:6])
    np.testing.assert_array_equal(route[:, 2], baseline[:, 2])
    np.testing.assert_allclose(route[-1, :2] - baseline[-1, :2], delta)
    with pytest.raises(ValueError, match="Invalid stance"):
        ToteWalk(departure_steps=len(walk.approach))
    with pytest.raises(ValueError, match="stride"):
        walk.route(np.asarray(walk.stance_xy_m) + np.array([0.0, 0.44]))


def test_touchdown_relief_preserves_physical_goal(pickup: KeypointPoses) -> None:
    source = KeypointPoses(np.array([[-0.47, 0.08, 0.72]]), np.array([[1.0, 0, 0, 0]]))
    end = np.array([-0.91, 2.56, 0.9125])
    rotation = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)

    def stages(walk: ToteWalk) -> tuple[PoseStage, ...]:
        candidate = ToteCandidate(walk=walk, feedback=ToteFeedback(), persistent_feedback=True)
        return tote_stages(
            candidate, pickup, source, end - source.positions[0], destination_orientation=rotation
        )

    baseline = stages(ToteWalk())
    eased = stages(ToteWalk(touchdown_relief=0.016, descent_seconds=3.4))
    assert eased[-4].duration == 3.4
    assert eased[-4].object_goal is not None
    np.testing.assert_allclose(eased[-4].object_goal.positions[0], end)
    for i in (-4, -3):
        np.testing.assert_allclose(
            eased[i].target.positions - baseline[i].target.positions,
            np.array([[0, 0, 0.016], [0, 0, 0.016], [0, 0, 0]]),
        )
    np.testing.assert_array_equal(eased[-2].target.positions, baseline[-2].target.positions)


def test_pickup_approach_uses_observed_feet_and_tote_relative_goal(pickup: KeypointPoses) -> None:
    candidate = ToteCandidate(feedback=ToteFeedback(), pickup_steps=PickupSteps())
    source = KeypointPoses(np.array([[-0.47, 0.08, 0.72]]), np.array([[1.0, 0, 0, 0]]))
    pickup.positions[:, 0] += 0.09
    stages = tote_stages(candidate, pickup, source, np.zeros(3))
    start = KeypointPoses(pickup.positions.copy(), pickup.orientations.copy())
    order = [4, 5, 1]
    start.positions[order] = stages[0].target.positions
    start.orientations[order] = stages[0].target.orientations
    target = stages[1].target
    assert target.positions[2, 0] == pytest.approx(-0.004)
    assert candidate.pickup_steps is not None
    motion = candidate.pickup_steps.reference(start, target, 3.0)
    np.testing.assert_allclose(motion.positions[0], start.positions, atol=1.0e-10)
    np.testing.assert_allclose(motion.positions[-1, order], target.positions, atol=1.0e-10)
    feet = motion.positions[:, 2:4]
    np.testing.assert_allclose(feet[-1, :, 2], 0.035, atol=1e-10)
    assert np.max((np.linalg.norm(np.diff(feet, axis=0), axis=-1) > 1.0e-7).sum(axis=1)) == 1
    assert np.min(np.max(feet[:, :, 2], axis=0)) > 0.12
    start.positions[2, 2] += 0.04
    with pytest.raises(ValueError, match="flat"):
        candidate.pickup_steps.reference(start, target, 3.0)


@pytest.mark.parametrize(
    ("lead", "stagger", "first"),
    [("right", 0.024, 0), ("left", -0.024, 1), ("right", 0.065, 1), (None, 0.024, 1)],
)
def test_pickup_lead_only_overrides_near_square_feet(
    pickup: KeypointPoses, lead: Literal["right", "left"] | None, stagger: float, first: int
) -> None:
    target = KeypointPoses(
        pickup.positions[[4, 5, 1]].copy(), pickup.orientations[[4, 5, 1]].copy()
    )
    steps = PickupSteps(lead_foot=lead)
    stance = steps.stance(target)
    pickup.positions[2:4, :2] = stance.targets - 0.12 * stance.forward
    pickup.positions[2, :2] += stagger * stance.forward
    path = steps.reference(pickup, target, 3.0).positions
    raised = path[:, 2:4, 2] > 0.05
    assert np.argmin(raised.argmax(axis=0)) == first
    np.testing.assert_allclose(path[-1, 2:4, :2], stance.targets)


def test_longer_pickup_approach_splits_both_swings(pickup: KeypointPoses) -> None:
    target = KeypointPoses(
        pickup.positions[[4, 5, 1]].copy(), pickup.orientations[[4, 5, 1]].copy()
    )
    pickup.positions[2:4, 0] += 0.26
    steps = PickupSteps(heel_offset=0.0)
    motion = steps.reference(pickup, target, 3.0)
    raised = motion.positions[:, 2:4, 2] > 0.05
    assert np.array_equal((raised[1:] & ~raised[:-1]).sum(axis=0), [2, 2])
    assert not np.any(raised.all(axis=1))
    np.testing.assert_array_equal(motion.positions[0], pickup.positions)
    np.testing.assert_allclose(
        motion.positions[-1, 2:4, :2].mean(axis=0), target.positions[2, :2], atol=1.0e-10
    )
    pickup.positions[2:4, 0] += 0.20
    with pytest.raises(ValueError, match="outside"):
        steps.reference(pickup, target, 3.0)


def test_pressure_preview_starts_over_the_measured_feet_and_keeps_stance() -> None:
    feet = np.array([[0, -0.1], [0, 0.1], [0.2, -0.1], [0.2, 0.1]])
    phase = (np.arange(201) - 75) / 25
    center = SupportPreview().center(phase, feet, 0.2, 0)
    np.testing.assert_allclose(center[[0, -1]], np.array([[0, 0], [0.2, 0]]), atol=1e-12)
    # While the right foot is in swing the left is the pressure target.
    for i, support in ((87, feet[1]), (112, feet[2])):
        accel = (center[i + 1] + center[i - 1] - 2 * center[i]) * 50**2
        np.testing.assert_allclose(center[i] - accel * 0.76 / 9.81, support, atol=1e-10)


def test_opening_turn_rejects_reversed_or_unsafe_landings() -> None:
    for feet in (
        ((0.21, 0.28, 110),),
        ((0.03, 0.22, 105), (0.25, 0.28, 110)),
        ((0.21, 0.28, 110), (0.15, 0.27, 105)),
        ((0.21, 0.28, 110), (0.03, 0.23, 200)),
        ((0.21, 1.9, 110), (0.03, 0.23, 110)),
    ):
        with pytest.raises(ValueError):
            SupportPreview.model_validate({"initial_landings": feet})


def test_opening_turn_preserves_the_grasp_and_changes_both_landings(pickup: KeypointPoses) -> None:
    first = ((0.22, 0.299, 100.0), (0.007, 0.222, 115.0))
    preview = SupportPreview(initial_landings=first)
    walk = ToteWalk(preview=preview, step_seconds=0.48, smoothing_seconds=0.07)
    path = walk.reference(pickup, np.array([-0.91, 2.095]))
    # At t=1.5+2*0.48 s both departures have just landed.
    np.testing.assert_allclose(path.positions[123, 2:4, :2], np.asarray(first)[:, :2])
    np.testing.assert_allclose(path.positions[0], pickup.positions, atol=1e-12)
    ankles = path.positions[:, 2:4]
    moving = np.linalg.norm(np.diff(ankles, axis=0), axis=-1) > 1e-7
    assert np.max(moving.sum(axis=1)) == 1
    left = Rotation.from_quat(path.orientations[:, 4].copy(), scalar_first=True)
    offsets = left.inv().apply(path.positions[:, 5] - path.positions[:, 4])
    np.testing.assert_allclose(np.diff(offsets, axis=0), 0.0, atol=1e-12)


def test_opening_stride_is_checked_against_the_measured_feet(pickup: KeypointPoses) -> None:
    plan = SupportPreview(initial_landings=((0.25, 0.49, 105.0), (0.03, 0.49, 110.0)))
    pickup.positions[3, 1] = -0.12
    with pytest.raises(ValueError, match="ankle transfer"):
        ToteWalk(preview=plan).reference(pickup, np.array([-0.91, 2.095]))


def test_continue_pickup_stance_without_reanchoring_to_slip(pickup: KeypointPoses) -> None:
    steps = PickupSteps(heel_offset=0.048, height=0.104)
    reach = KeypointPoses(pickup.positions[[4, 5, 1]].copy(), pickup.orientations[[4, 5, 1]].copy())
    approach = steps.reference(pickup, reach, 4)
    shifted = KeypointPoses(approach.positions[-1].copy(), approach.orientations[-1].copy())
    shifted.positions[2:4, 1] += 0.012
    down = KeypointPoses(reach.positions.copy(), reach.orientations.copy())
    down.positions[0, 2] -= 0.10
    update = ReferenceUpdate(down, 2, walk=steps.stance(reach))
    frames = update.trajectory(shifted).window(0, [0, 10, 50, 100, 120])
    assert frames.mode == "five_point"
    for positions, orientations in zip(frames.positions, frames.orientations, strict=True):
        np.testing.assert_allclose(positions[2:4], approach.positions[-1, 2:4], atol=1e-10)
        before = Rotation.from_quat(approach.orientations[-1, 2:4].copy(), scalar_first=True)
        after = Rotation.from_quat(orientations[2:4], scalar_first=True)
        np.testing.assert_allclose((before.inv() * after).magnitude(), 0, atol=1e-10)
    np.testing.assert_allclose(frames.positions[0, [4, 5, 1]], reach.positions)
    np.testing.assert_allclose(frames.positions[-1, [4, 5, 1]], down.positions)
    with pytest.raises(ValueError, match="bounded"):
        replace(update, duration=0.1).trajectory(shifted)


def test_rim_depth_accounts_for_the_hip_without_extending_the_arm_limit() -> None:
    steps = PickupSteps(reach=0.445)
    assert steps.reach_at(0.28) == steps.reach
    assert steps.reach_at(0.38) == pytest.approx(0.49)
    assert steps.reach_at(steps.max_depth) == pytest.approx(0.51)
    for depth in (steps.max_depth + 0.001, -0.02, float("nan")):
        with pytest.raises(ValueError, match="support"):
            steps.reach_at(depth)
