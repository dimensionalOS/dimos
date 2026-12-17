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
from pydantic import ValidationError
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.manipulation import ObjectObservation, PoseStage, ReferenceUpdate
from dimos.robot.unitree.g1.motion_reference import KeypointPoses
from dimos.robot.unitree.g1.tote_program import (
    ToteCandidate,
    ToteFeedback,
    ToteProgram,
    placement_from_carry,
    table_stages,
    tote_stages,
)
from dimos.robot.unitree.g1.tote_walk import PickupSteps


def test_loaded_placement_preserves_both_grasps_until_release() -> None:
    object_position = np.array([-1.3, 1.4, 0.8])
    object_rotation = Rotation.from_euler("xyz", [0.05, 0.12, 0.3])
    local_positions = np.array([[0.1, -0.15, 0.3], [0.1, 0.15, 0.3]])
    local_rotations = Rotation.from_euler("xyz", [[0.1, 0.9, 3.0], [-0.1, 1.0, 3.1]])
    positions = np.zeros((6, 3))
    positions[:2] = [[-0.8, 1.3, 0.76], [-0.8, 1.3, 0.81]]
    positions[4:] = object_position + object_rotation.apply(local_positions)
    orientations = np.tile(Rotation.from_euler("z", -2.9).as_quat(scalar_first=True), (6, 1))
    orientations[4:] = (object_rotation * local_rotations).as_quat(scalar_first=True)
    destination = KeypointPoses(
        np.array([[-0.91, 2.56, 0.9125]]),
        Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)[None],
    )
    stages = placement_from_carry(
        KeypointPoses(positions, orientations),
        KeypointPoses(object_position[None], object_rotation.as_quat(scalar_first=True)[None]),
        destination,
    )
    for stage in stages:
        wrists = Rotation.from_quat(stage.target.orientations[:2], scalar_first=True)
        inferred = wrists * local_rotations.inv()
        np.testing.assert_allclose((inferred[0].inv() * inferred[1]).magnitude(), 0, atol=1e-12)
        objects = stage.target.positions[:2] - inferred.apply(local_positions)
        np.testing.assert_allclose(objects[0], objects[1], atol=1e-12)
        if stage.name == "place":
            np.testing.assert_allclose(objects[0], destination.positions[0], atol=1e-12)
            expected = Rotation.from_quat(destination.orientations[0], scalar_first=True)
            assert (inferred[0].inv() * expected).magnitude() < 1e-12
        assert stage.opening == (1.0 if stage.name in ("release", "retract", "settle") else 0.0)
    np.testing.assert_allclose(
        positions[4:], object_position + object_rotation.apply(local_positions)
    )


@pytest.mark.parametrize("field", ["mass", "friction", "seed", "spawn_xy", "lift_clearance_m"])
def test_candidate_cannot_change_physics_initial_conditions_or_grading(field: str) -> None:
    with pytest.raises(ValidationError):
        ToteCandidate.model_validate({field: 0.1})


@pytest.mark.parametrize(
    "settings", [{"grasp_x": float("nan")}, {"max_offset": 0.2}, {"torso_shift": [0.4, 0, 0]}]
)
def test_invalid_or_unbounded_candidate_is_rejected(
    settings: dict[str, float | list[float]],
) -> None:
    with pytest.raises(ValidationError):
        ToteCandidate.model_validate(settings)


def test_late_feedback_correction_finishes_before_the_next_stage() -> None:
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    observed = KeypointPoses(np.full((2, 3), 0.015), target.orientations[:2].copy())
    candidate = ToteCandidate(feedback_gain=0.7, max_corrections=1, feedback_stages=("lower",))
    program = ToteProgram(
        candidate,
        (
            PoseStage("lower", target, 2.0, 1.0),
            PoseStage("close", target, 2.0, 0.0),
        ),
    )
    first = program.step(0.0, observed, settled=False)
    assert first and first.duration == 2.0
    assert program.step(2.4, observed, settled=False) is None
    correction = program.step(2.49, observed, settled=True)
    assert correction is not None and correction.correction
    assert program.step(3.51, observed, settled=True) is None
    assert program.phase == "lower"
    assert program.opening == 1
    assert program.step(4.0, observed, settled=True) is not None
    assert program.phase == "close"
    assert program.opening == 0


@pytest.mark.parametrize("pivot_height", [0.075, 0.1])
def test_tilt_preserves_grasp_transform_and_place_restores_orientation(pivot_height: float) -> None:
    initial = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    object_pose = KeypointPoses(np.array([[-0.47, 0.08, 0.72]]), np.array([[1.0, 0, 0, 0]]))
    candidate = ToteCandidate(
        pitch=45, object_pitch_lift=25, object_lift_z=0.17, lift_pivot_height=pivot_height
    )
    stages = {
        s.name: s for s in tote_stages(candidate, initial, object_pose, np.array([0.0, 0.16, 0]))
    }
    centre = object_pose.positions[0] + [0, 0, pivot_height]
    turn = Rotation.from_euler("y", 25, degrees=True)
    np.testing.assert_allclose(
        turn.inv().apply(stages["lift"].target.positions[:2] - centre - [0, 0, 0.17]),
        stages["close"].target.positions[:2] - centre,
    )
    lifted_rotation = Rotation.from_quat(stages["lift"].target.orientations[:2], scalar_first=True)
    original_rotation = Rotation.from_quat(
        stages["close"].target.orientations[:2], scalar_first=True
    )
    np.testing.assert_allclose(
        (turn.inv() * lifted_rotation * original_rotation.inv()).magnitude(), 0, atol=1e-12
    )
    np.testing.assert_allclose(
        stages["place"].target.positions[:2],
        stages["close"].target.positions[:2] + np.array([0, 0.16, 0]),
    )
    np.testing.assert_allclose(
        stages["place"].target.orientations, stages["close"].target.orientations
    )
    np.testing.assert_array_equal(initial.positions, np.zeros((6, 3)))


@pytest.fixture
def feedback_program() -> tuple[ToteProgram, KeypointPoses]:
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    program = ToteProgram(
        ToteCandidate(feedback=ToteFeedback()),
        tuple(PoseStage(name, target, 1.0, 0) for name in ("close", "lift", "carry")),
        object_position=(0, 0, 0),
    )
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    return program, wrists


def _observation(
    now: float,
    forces: tuple[float, float] = (2.0, 2.0),
    clearance: float = 0.1,
    support: float = 0.0,
) -> ObjectObservation:
    return ObjectObservation(now, (0, 0, 0), forces, support, clearance)


@pytest.mark.parametrize("converges", [True, False])
def test_unsettled_wrist_cannot_skip_rim_alignment(converges: bool) -> None:
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    wrists = KeypointPoses(np.array([[0, 0.016, 0.022], [0, 0, 0]]), target.orientations[:2])
    program = ToteProgram(
        ToteCandidate(
            feedback=ToteFeedback(seating_tolerance_m=0.01), feedback_gain=0.7, max_corrections=1
        ),
        (PoseStage("lower", target, 2, 1), PoseStage("close", target, 2, 0)),
        object_position=(0, 0, 0),
    )

    def update(now: float, settled: bool) -> ReferenceUpdate | None:
        return program.step(
            now,
            wrists,
            settled=settled,
            observation=_observation(now, forces=(0, 0), clearance=0, support=8),
        )

    update(0, False)
    assert update(2.5, False) is None
    assert "Seat both jaws" in (program.wait_reason or "")
    assert program.phase == "lower" and program.opening == 1
    correction = update(2.6, True)
    assert correction and correction.correction
    assert update(4.12, True) is None
    if converges:
        wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
        assert update(4.14, True) is not None
        assert program.phase == "close" and program.opening == 0
    else:
        with pytest.raises(ValueError, match="Seat both jaws"):
            update(6.7, True)
        assert program.phase == "lower" and program.opening == 1


def test_clock_completion_cannot_advance_without_a_grasp(
    feedback_program: tuple[ToteProgram, KeypointPoses],
) -> None:
    program, wrists = feedback_program
    for now in (0, 1, 1.5, 2.0):
        program.step(now, wrists, settled=True, observation=_observation(now, forces=(0, 0)))
    assert program.phase == "close"
    with pytest.raises(ValueError, match="progress gate timed out"):
        program.step(4.01, wrists, settled=True, observation=_observation(4.01, forces=(0, 0)))
    assert program.opening == 0


def test_lift_requires_clearance_and_lost_contact_stops_carry(
    feedback_program: tuple[ToteProgram, KeypointPoses],
) -> None:
    program, wrists = feedback_program
    program.step(0, wrists, settled=True, observation=_observation(0))
    program.step(1.6, wrists, settled=True, observation=_observation(1.6))
    assert program.phase == "lift"
    program.step(3.2, wrists, settled=True, observation=_observation(3.2, clearance=0, support=5))
    assert program.phase == "lift"
    program.step(3.3, wrists, settled=True, observation=_observation(3.3))
    assert program.phase == "carry"
    program.step(3.4, wrists, settled=True, observation=_observation(3.4, forces=(0, 0)))
    with pytest.raises(ValueError, match="Lost bilateral grasp"):
        program.step(3.6, wrists, settled=True, observation=_observation(3.6, forces=(0, 0)))
    assert program.opening == 0


def test_feedback_cannot_run_without_current_observations(
    feedback_program: tuple[ToteProgram, KeypointPoses],
) -> None:
    program, wrists = feedback_program
    with pytest.raises(ValueError, match="fresh object/contact"):
        program.step(1, wrists, settled=True)
    with pytest.raises(ValueError, match="fresh object/contact"):
        program.step(1, wrists, settled=True, observation=_observation(0))


def test_placement_support_can_take_the_load_without_a_false_lost_grasp() -> None:
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    program = ToteProgram(
        ToteCandidate(feedback=ToteFeedback()),
        (PoseStage("place", target, 1.0, 0), PoseStage("release", target, 1.0, 1)),
        object_position=(0, 0, 0),
    )
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    for now in (0, 0.2, 0.4, 0.8):
        program.step(
            now, wrists, settled=True, observation=_observation(now, forces=(0, 0), support=10)
        )
    assert program.phase == "place"
    program.step(
        1.6, wrists, settled=True, observation=_observation(1.6, forces=(0, 0), support=10)
    )
    assert program.phase == "release"
    assert program.opening == 1


def test_displaced_object_requires_a_fresh_plan() -> None:
    target = KeypointPoses(np.zeros((3, 3)), np.tile([1.0, 0, 0, 0], (3, 1)))
    program = ToteProgram(
        ToteCandidate(feedback=ToteFeedback()),
        (PoseStage("lower", target, 2, 1),),
        object_position=(0, 0, 0),
    )
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])
    program.step(0, wrists, settled=True, observation=_observation(0))
    with pytest.raises(ValueError, match="Object moved before grasp"):
        program.step(
            0.1,
            wrists,
            settled=True,
            observation=ObjectObservation(0.1, (0.04, 0, 0), (0, 0), 10, 0),
        )
    assert program.phase == "lower"


@pytest.mark.parametrize(
    ("support", "clearance", "problem"),
    [(8.0, 0.0, "Still supported"), (0.6, 0.0, "Still supported"), (0.0, 0.002, "corner")],
)
def test_alignment_checks_an_airborne_load_and_freezes_at_unexpected_support(
    support: float, clearance: float, problem: str
) -> None:
    candidate = ToteCandidate(
        feedback=ToteFeedback(),
        feedback_gain=0.7,
        max_corrections=2,
        feedback_stages=("lower", "carry", "preplace", "place"),
        persistent_feedback=True,
        table_alignment_height=0.035,
    )
    robot = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    source = KeypointPoses(np.array([[-0.47, 0.08, 0.729]]), np.array([[1.0, 0, 0, 0]]))
    dest = np.array([-0.47, -0.065, 0.729])
    stages = table_stages(candidate, robot, source, dest)
    assert [s.name for s in stages[6:10]] == ["carry", "preplace", "place", "release"]
    align = stages[7]
    assert align.object_goal is not None
    np.testing.assert_allclose(align.object_goal.positions[0], [-0.47, -0.065, 0.764])
    program = ToteProgram(candidate, (align, stages[8]), object_position=tuple(source.positions[0]))
    wrists = KeypointPoses(align.target.positions[:2], align.target.orientations[:2])
    for now in (0.0, 1.0, 2.4, 2.6):
        result = program.step(
            now,
            wrists,
            settled=True,
            observation=ObjectObservation(
                now, (-0.47, -0.045, 0.729), (5, 6), support, clearance, (1, 0, 0, 0)
            ),
        )
        if now > 0:
            assert result is None
        assert program.phase == "preplace" and program.opening == 0
    assert problem in (program.wait_reason or "")
    assert program.corrections == 0


def test_table_alignment_requires_a_correctable_reference() -> None:
    with pytest.raises(ValidationError, match="alignment requires"):
        ToteCandidate(table_alignment_height=0.03)


@pytest.mark.parametrize("x", [-0.52, -0.47, -0.42])
def test_local_depth_prior_never_shifts_wrist_targets_or_orientation(x: float) -> None:
    robot = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    source = KeypointPoses(np.array([[-0.47, 0.08, 0.729]]), np.array([[1.0, 0, 0, 0]]))
    candidate = ToteCandidate(feedback=ToteFeedback())
    destination = np.array([x, -0.065, 0.729])
    nominal = table_stages(candidate, robot, source, destination)
    leaned = table_stages(
        candidate.model_copy(update={"table_reach_fraction": 0.5}), robot, source, destination
    )
    for i, (before, after) in enumerate(zip(nominal, leaned, strict=True)):
        np.testing.assert_array_equal(before.target.positions, after.target.positions)
        np.testing.assert_array_equal(before.target.orientations[:2], after.target.orientations[:2])
        r0 = Rotation.from_quat(before.target.orientations[2], scalar_first=True)
        r1 = Rotation.from_quat(after.target.orientations[2], scalar_first=True)
        pitch = np.arcsin(0.0125 / 0.248) if i >= 6 and x < -0.47 else 0
        np.testing.assert_allclose((r0.inv() * r1).as_rotvec(), [0, pitch, 0], atol=1e-10)


@pytest.mark.parametrize("lateral", [-0.145, 0.0, 0.145])
@pytest.mark.parametrize("forward", [0.05, 0.001, 0, -0.05])
def test_deeper_spot_turns_torso_towards_load_only_after_pickup(
    lateral: float, forward: float
) -> None:
    robot = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    source = KeypointPoses(np.array([[-0.47, 0.08, 0.729]]), np.array([[1.0, 0, 0, 0]]))
    steps = PickupSteps(reach=0.445, heel_offset=0)
    candidate = ToteCandidate(feedback=ToteFeedback(), pickup_steps=steps, table_reach_fraction=1.0)
    destination = source.positions[0] + np.array([-forward, lateral, 0])
    neutral = candidate.model_copy(update={"table_reach_fraction": 0.0})
    flat = table_stages(neutral, robot, source, destination)
    turning = table_stages(candidate, robot, source, destination)
    for i, (before, after) in enumerate(zip(flat, turning, strict=True)):
        np.testing.assert_array_equal(before.target.positions, after.target.positions)
        np.testing.assert_array_equal(before.target.orientations[:2], after.target.orientations[:2])
        if i < 6 or forward <= 0 or np.hypot(forward, lateral) <= 0.035:
            np.testing.assert_array_equal(before.target.orientations, after.target.orientations)
            continue
        base = Rotation.from_quat(before.target.orientations[2], scalar_first=True)
        leaned = Rotation.from_quat(after.target.orientations[2], scalar_first=True)
        yaw, pitch, roll = (base.inv() * leaned).as_euler("ZYX")
        assert np.isclose(roll, 0)
        assert np.isclose(pitch, np.arcsin(0.5 * forward / 0.248))
        assert abs(yaw) <= pitch + 1e-10
        bearing = np.arctan2(-0.5 * lateral, steps.reach + 0.5 * forward)
        assert np.isclose(yaw, np.clip(bearing / 2, -pitch, pitch))
