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

"""One registered loose pump, six seated, then a bilateral opposing-bench delivery."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.agents.skills.contextual import ContextualSkills
from dimos.control._control_test_helpers import LocalTransport
from dimos.hardware.end_effectors.unitree.dex1.kinematics import Dex1Calibration
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.orchestration.action_routine import Routine
from dimos.perception.localize.pump_bottles import PumpInventory, RimClearance, SideGrasp
from dimos.robot.unitree.g1 import packing, packing_control
from dimos.robot.unitree.g1.body_reference import BodyState
from dimos.robot.unitree.g1.carry import (
    ACTION_STRIDE,
    PITCH_RESPONSE,
    CarryActor,
    CarryPitch,
    carry_observation,
    pitch_about_grip,
)
from dimos.robot.unitree.g1.gravity_support import GravitySupport, _project
from dimos.robot.unitree.g1.manipulation import ProgramExecution
from dimos.robot.unitree.g1.motion_reference import (
    FloatArray,
    KeypointPoses,
    MotorTargets,
    SparseReference,
)
from dimos.robot.unitree.g1.packing import (
    ArmHome,
    CarryAttitude,
    PackingApproach,
    PackingCandidate,
    PackingFeedback,
    PackingProgram,
    PackingRecovery,
    PackingSite,
    WristCorrection,
    WristFeedback,
)
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.pickup_policy import PickupRequest
from dimos.robot.unitree.g1.tote_walk import OpposingTables, PickupSteps
from dimos.spec.actions import Action

SITE = PackingSite(
    roles=TransferRoles(
        item="bin",
        item_name="Blue tote",
        source="bench",
        source_name="Bench",
        destination="counter",
    ),
    source=WorkSurface("bench", (-0.94, -0.30), (-0.58, 0.65), 0.75, ("+x",)),
    destination=WorkSurface("counter", (1.23, 1.93), (-0.58, 0.65), 0.79, ("-x",)),
    mark_xy_m=(0.0, 0.0),
    goal_xy_m=(1.41, 0.0),
    tote_m=(0.29, 0.19, 0.105),
    scene_sha256="a" * 64,
    survey_sha256="b" * 64,
)
POLICY = PackingCandidate(name="test", hypothesis="A fixed pair of pinches", walk=OpposingTables())
LOOSE = ((-0.40, -0.25),)
PACKED = ((-0.51, 0.045), (-0.49, -0.015), (-0.45, 0.045), (-0.42, -0.015), (-0.395, 0.045))
LOAD = Action(verb="load", target="bin")
DELIVER = Action(verb="deliver", target="counter")


def observed(
    stamp: float, *, displacement: float = 0.0, full: bool = False, end: bool = False
) -> PumpInventory:
    x, y = SITE.goal_xy_m if end else (-0.455, 0.0)
    h = (SITE.destination if end else SITE.source).height
    frame = np.eye(4)
    frame[:3, :3] = Rotation.from_euler("z", np.pi / 2).as_matrix()
    frame[:3, 3] = [x + displacement, y, h]
    transform = Transform.from_matrix(frame, frame_id="survey", child_frame_id="bin", ts=stamp)
    packed = (*PACKED, (-0.44, -0.076)) if full else PACKED
    return PumpInventory(
        transform, h, tuple((a + x + 0.455, b) for a, b in packed), () if full else LOOSE
    )


def standing() -> KeypointPoses:
    return KeypointPoses(
        np.array(
            [
                [0, 0, 0.78],
                [0, 0, 0.815],
                [0, -0.10, 0.035],
                [0, 0.10, 0.035],
                [0.4, 0.15, 1.06],
                [0.4, -0.15, 1.06],
            ]
        ),
        Rotation.identity(6).as_quat(scalar_first=True),
    )


def motor(stamp: float, side: str, shaft: float, effort: float) -> JointState:
    return JointState(
        ts=stamp, name=[f"{side}_dex1/motor"], position=[shaft], velocity=[0], effort=[effort]
    )


def _relocated(
    t: float, shift: tuple[float, float], loose: tuple[float, float] | None
) -> PumpInventory:
    sample = observed(t)
    matrix = sample.container.to_matrix()
    matrix[:2, 3] += shift
    return replace(
        sample,
        container=Transform.from_matrix(matrix, frame_id="survey", child_frame_id="bin", ts=t),
        packed=tuple((x + shift[0], y + shift[1]) for x, y in sample.packed),
        loose=(loose,) if loose else (),
    )


def _approaching(yaw: float, dx: float, dy: float) -> KeypointPoses:
    pose = standing()
    turn = Rotation.from_euler("z", yaw)
    return KeypointPoses(
        turn.apply(pose.positions) + np.array([dx, dy, 0]),
        (turn * Rotation.identity(6)).as_quat(scalar_first=True),
    )


@pytest.mark.parametrize("yaw,dx,dy", [(-0.2, 0.02, 0.06), (0.48, 0.0, -0.02), (0.0, -0.16, 0.0)])
@pytest.mark.parametrize("occluded", [False, True])
def test_load_lines_up_then_uses_only_post_step_inventory(
    yaw: float, dx: float, dy: float, occluded: bool
) -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    pose = _approaching(yaw, dx, dy)
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (-0.02, 0.09), None if occluded else (-0.42, -0.17)))
    offer = owner.context(10.13, None, pose)
    load = offer.resolve(LOAD, offer.revision)
    assert load.position == pytest.approx((-0.475, 0.09, 0.75))
    program = owner.prepare(LOAD, 10.13, pose)
    assert isinstance(program, PackingProgram)
    assert [s.name for s in program.stages] == ["steady", "align"]
    wrists = KeypointPoses(pose.positions[4:6], pose.orientations[4:6])
    program.step(10.14, wrists, settled=True)
    step = program.step(program.reference_end + 0.44, wrists, settled=True)
    assert step and isinstance(step.walk, PickupSteps)
    walk = step.trajectory(pose)
    np.testing.assert_allclose(walk.positions[0], pose.positions, atol=1e-8)
    np.testing.assert_allclose(walk.positions[-1, 1, :2], (0.025, -0.09), atol=1e-8)
    assert np.min(np.max(walk.positions[:, 2:4, 2], axis=0)) > 0.10
    landed = _approaching(0, 0.025, -0.09)
    wrists = KeypointPoses(landed.positions[4:6], landed.orientations[4:6])
    end = program.reference_end
    program.correct(end, landed)
    # Both pre-landing views are recent. Neither may authorize the reach.
    for t in (end - 0.10, end - 0.01):
        inputs.count(t, _relocated(t, (-0.02, 0.09), (-0.42, -0.17)))
    assert program.step(end + 0.44, wrists, settled=True) is None
    assert program.needs_camera and program.phase == "align"
    for t in (end + 0.45, end + 0.57):
        inputs.count(t, _relocated(t, (-0.025, 0.08), (-0.46, -0.23)))
    assert program.step(end + 0.59, wrists, settled=True)
    assert program.phase == "raise" and program.wait_reason is None
    lower = next(s for s in program.stages if s.name == "lower")
    assert lower.target.positions[0, 1] == pytest.approx(0.23)
    np.testing.assert_allclose(program.home.positions, landed.positions[[4, 5, 1]])


def test_turning_out_of_view_can_only_authorize_empty_handed_alignment() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    pose = _approaching(0.7, 0.01, 0.0)
    with pytest.raises(ValueError, match="recent"):
        owner.prepare(LOAD, 12.0, standing())
    program = owner.prepare(LOAD, 12.0, pose)
    assert isinstance(program, PackingProgram)
    assert [s.name for s in program.stages] == ["steady", "align"]
    wrists = KeypointPoses(pose.positions[4:6], pose.orientations[4:6])
    program.step(12.02, wrists, settled=True)
    program.step(program.reference_end + 0.44, wrists, settled=True)
    with pytest.raises(ValueError, match="recent"):
        program.step(program.reference_end + 1.2, wrists, settled=True)
    assert program.phase == "align" and program.openings == (1, 1)
    assert not program.verified


def test_clipped_rim_can_guide_a_turn_but_only_new_inventory_can_choose_a_hand() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (0.0, 0.0), None))
    inputs.count(10.24, _relocated(10.24, (0.0, -0.02), None))
    pose = _approaching(0.7, 0, 0)
    program = owner.prepare(LOAD, 12.0, pose)
    assert isinstance(program, PackingProgram)
    assert program.stages[-1].target.positions[2, 1] == pytest.approx(0.0)
    now = 12.02
    for landed_y, expected in ((0.0, "steady"), (0.08, "raise")):
        wrists = KeypointPoses(pose.positions[4:6], pose.orientations[4:6])
        if program.index == -1:
            program.step(now, wrists, settled=True)
        assert program.phase == "steady"
        program.step(program.reference_end + 0.44, wrists, settled=True)
        assert program.phase == "align"
        pose = _approaching(0, 0.005, landed_y)
        end = program.reference_end
        program.correct(end, pose)
        wrists = KeypointPoses(pose.positions[4:6], pose.orientations[4:6])
        for t in (end + 0.12, end + 0.24):
            inputs.count(t, _relocated(t, (0.0, 0.0), (-0.41, 0.25)))
        now = end + 0.44
        assert program.step(now, wrists, settled=True)
        assert program.phase == expected
        now += 0.02
    assert program.hand == 1


def test_free_wrists_clear_both_edges_without_changing_high_or_distant_targets() -> None:
    wrists = np.array(
        [[[0.24, 0.05, 0.75], [-1.17, 0.1, 0.8]], [[0.35, 0.12, 1.17], [-1.27, 1.0, 0.73]]]
    )
    before = wrists.copy()
    SITE.clear_worktops(wrists)
    np.testing.assert_array_equal(wrists[1], before[1])
    np.testing.assert_array_equal(wrists[..., 1:], before[..., 1:])
    assert wrists[0, 0, 0] + 0.18 < -SITE.source.x[1]
    assert wrists[0, 1, 0] - 0.18 > -SITE.destination.x[0]


def test_prepacked_source_offers_delivery_only_after_fresh_inventory() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    inputs.count(10.0, observed(10.0, full=True))
    partial = owner.context(10.01, None, standing())
    with pytest.raises(ValueError):
        partial.resolve(DELIVER, partial.revision)
    inputs.count(10.12, observed(10.12, full=True))
    menu = owner.context(10.13, None, standing())
    assert menu.state == "loaded" and menu.current is None
    menu.resolve(DELIVER, menu.revision)
    with pytest.raises(ValueError, match="already loaded"):
        menu.resolve(LOAD, menu.revision)
    transfer = owner.prepare(DELIVER, 10.13, standing())
    assert isinstance(transfer, PackingProgram) and not transfer.loading
    expired = owner.context(11.13, None, standing())
    with pytest.raises(ValueError):
        expired.resolve(DELIVER, expired.revision)


def test_offer_and_dispatch_share_feet_and_reach_checks() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    stale = owner.context(10.13, None, standing())
    stale.resolve(LOAD, stale.revision)
    too_far = _approaching(0, -0.60, 0)
    menu = owner.context(10.13, None, too_far)
    with pytest.raises(ValueError, match="cm ahead"):
        menu.resolve(LOAD, menu.revision)
    with pytest.raises(ValueError, match="cm ahead"):
        owner.prepare(LOAD, 10.13, too_far)
    for t in (11, 11.12):
        inputs.count(t, _relocated(t, (-0.02, 0.0), (-0.42, -0.183)))
    with pytest.raises(ValueError, match="fingers would hit"):
        owner.prepare(LOAD, 11.13, standing())
    for t in (12, 12.12):
        inputs.count(t, _relocated(t, (-0.02, 0.0), (-0.78, -0.50)))
    with pytest.raises(ValueError, match="closer"):
        owner.prepare(LOAD, 12.13, standing())


def test_right_hand_pickup_checks_the_matching_shaft_and_release() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (0.0, 0.076), (-0.41, 0.33)))
    program = owner.prepare(LOAD, 10.13, standing())
    assert isinstance(program, PackingProgram) and program.hand == 1
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "close")
    assert program.openings == (1.0, 0.0)
    pose = standing()
    grip = program.stages[program.index].target
    assert grip.positions[1, 1] == pytest.approx(-0.33)
    pose.positions[[4, 5, 1]] = grip.positions
    pose.orientations[[4, 5, 1]] = grip.orientations
    program.correct(10.2, pose)
    owner.execution = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution.cancel("Operator stopped motion", 10.21)
    _hands(inputs, 10.22, closed=True)
    with pytest.raises(ValueError, match="both grippers"):
        owner.prepare(RECOVER, 10.23, pose)
    inputs.hands(10.24, motor(10.24, "left", 5.4, 0), motor(10.24, "right", 2.64, -0.31))
    recovery = owner.prepare(RECOVER, 10.25, pose)
    assert isinstance(recovery, PackingRecovery)
    assert recovery.stages[0].target.positions[1, 2] > pose.positions[5, 2] + 0.12
    np.testing.assert_allclose(recovery.stages[0].target.positions[0], pose.positions[4])


def test_landing_centres_the_body_even_after_an_offset_pickup() -> None:
    pose = standing()
    pose.positions[2:4, :2] += [0.02, -0.08]
    goal = np.array([-0.94, 0.0])
    path = OpposingTables().reference(pose, goal)
    np.testing.assert_allclose(path.positions[0], pose.positions, atol=1e-10)
    np.testing.assert_allclose(path.positions[-1, 1, :2], goal, atol=1e-6)
    np.testing.assert_allclose(path.positions[-1, 2:4, :2].mean(axis=0), goal, atol=1e-6)
    np.testing.assert_allclose(
        path.positions[-1, 4:6, :2], goal - pose.positions[4:6, :2], atol=1e-6
    )


def test_completion_requires_camera_evidence_and_live_receipt() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    menu = owner.context(10, None)
    with pytest.raises(ValueError):
        menu.resolve(LOAD, menu.revision)
    inputs.count(10, observed(10))
    inputs.count(10.12, observed(10.12))
    ready = owner.context(10.13, None)
    ready.resolve(LOAD, ready.revision)
    with pytest.raises(ValueError):
        ready.resolve(DELIVER, ready.revision)
    program = owner.prepare(LOAD, 10.13, standing())
    execution = ProgramExecution(program, "workspace", 10.13, "1" * 64)
    owner.execution = execution
    execution.state = "completed"
    assert owner.current and owner.current.state == "failed"
    program.verified = True
    stale = owner.context(42, None)
    with pytest.raises(ValueError):
        stale.resolve(DELIVER, stale.revision)
    for t in (42.0, 42.12):
        inputs.count(t, observed(t, full=True))
    loaded = owner.context(42.15, None)
    with pytest.raises(ValueError):
        loaded.resolve(DELIVER, ready.revision)
    loaded.resolve(DELIVER, loaded.revision)
    carry = owner.prepare(DELIVER, 42.15, standing())
    assert isinstance(carry, PackingProgram) and not carry.loading
    owner.execution = ProgramExecution(carry, "workspace", 42.15, "1" * 64)
    owner.execution.cancel("Operator stopped motion", 42.16)
    stopped = owner.context(42.17, None)
    assert stopped.current and stopped.current.state == "cancelled"
    assert all(offer.reason for offer in stopped.offers)
    with pytest.raises(ValueError):
        stopped.resolve(DELIVER, stopped.revision)


RECOVER = Action(verb="recover", target=SITE.roles.source)


def _hands(inputs: PackingFeedback, t: float, *, closed: bool = False) -> None:
    inputs.hands(
        t,
        motor(t, "left", 2.64 if closed else 5.4, -0.31 if closed else 0.0),
        motor(t, "right", 5.4, 0.0),
    )


PICK_BOTTLE = Action(verb="pick", target="bottle")
PLACE_BOTTLE = Action(verb="place", target=SITE.roles.item)
PICK_TOTE = Action(verb="pick", target=SITE.roles.item)
CARRY = Action(verb="carry", target=SITE.roles.destination)
PLACE_TOTE = Action(verb="place", target=SITE.roles.destination)


def _until_choice(run: ProgramExecution, pose: KeypointPoses) -> float:
    """Supply paired shaft measurements and the camera views at each stationary target."""
    program = run.program
    assert isinstance(program, PackingProgram)
    inputs = program.feedback
    now = run.last_tick or run.started_at
    while run.running and not program.waiting:
        now += 0.05
        phase = program.phase
        if program.loading or program.opening:
            _hands(inputs, now, closed=not program.opening)
        else:
            inputs.hands(now, motor(now, "left", 1.2, -0.31), motor(now, "right", 1.2, -0.31))
        if program.needs_camera:
            if phase in ("retract", "rest"):
                inputs.count(now, observed(now, full=True, end=phase == "rest"))
            else:
                center = (-0.455, 0.0) if phase == "hold" else SITE.goal_xy_m
                gap = {"hold": 0.13, "carry": 0.12, "center": 0.08, "place": 0.0}[phase]
                inputs.gap(now, RimClearance(now, center, gap, 0.002))
        update = run.advance(now, pose)
        if update:
            pose.positions[[4, 5, 1]] = update.target.positions
            pose.orientations[[4, 5, 1]] = update.target.orientations
    return now


@pytest.mark.parametrize("preloaded", [False, True])
def test_pick_carry_and_place_have_separate_receipts_and_one_continuous_grasp(
    preloaded: bool,
) -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t, full=preloaded))
    policy = POLICY.model_copy(update={"rim_opening": 0.23, "release_opening": 0.58})
    owner = PackingActions(policy, "1" * 64, inputs)
    pose = standing()
    before = owner.context(10.13, None, pose)
    routine = Routine(
        name="Transfer", steps=(PICK_BOTTLE, PLACE_BOTTLE, PICK_TOTE, CARRY, PLACE_TOTE)
    )
    routine.compile(before)
    pick = PICK_TOTE if preloaded else PICK_BOTTLE
    before.resolve(pick, before.revision)
    program = owner.prepare(pick, 10.13, pose)
    assert isinstance(program, PackingProgram)
    run = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution = run
    now = _until_choice(run, pose)
    picked = owner.context(now, None, pose)
    assert picked.current and picked.current.action == pick and picked.current.state == "succeeded"
    assert picked.possession and picked.possession.state == "held"
    assert picked.possession.gripper == ("both" if preloaded else "left")
    assert run.running and program.waiting and not program.opening
    assert not program.verified
    with pytest.raises(ValueError):
        picked.resolve(PLACE_TOTE, picked.revision)

    # The control loop keeps sampling contact while the user chooses the next action.
    now += 0.05
    if preloaded:
        inputs.hands(now, motor(now, "left", 1.2, -0.31), motor(now, "right", 1.2, -0.31))
    else:
        _hands(inputs, now, closed=True)
    assert run.advance(now, pose) is None
    assert run.choice_seconds == pytest.approx(0.05)
    assert not program.opening
    previous = picked
    for action in (CARRY, PLACE_TOTE) if preloaded else (PLACE_BOTTLE,):
        with pytest.raises(ValueError, match="expired"):
            previous.resolve(action, before.revision)
        offer = previous.resolve(action, previous.revision)
        assert offer.position is not None  # The Desktop target remains visible while holding.
        assert owner.prepare(action, now, pose) is program
        assert owner.current and owner.current.state == "running"
        assert previous.current and owner.current.id != previous.current.id
        assert not program.opening
        now = _until_choice(run, pose)
        previous = owner.context(now, None, pose)
        assert previous.current and previous.current.action == action
        assert previous.current.state == "succeeded"
        assert previous.possession and previous.possession.pickup == picked.current
        assert previous.possession.state == ("held" if action == CARRY else "released")
    assert previous.state == ("delivered" if preloaded else "loaded")
    assert program.verified and run.state == "completed"
    if preloaded:
        # The final command stays active after the routine exits. Feed that
        # aperture back to the same status query used by Spatial Desktop.
        assert program.openings == (policy.release_opening,) * 2
        left, right = map(Dex1Calibration().opening_position, program.openings)
        now += 0.02
        inputs.hands(now, motor(now, "left", left, 0), motor(now, "right", right, 0))
        final = owner.context(now, None, pose)
        assert final.possession and final.possession.state == "released"


@pytest.mark.parametrize(
    "steps", [(LOAD, DELIVER), (PICK_BOTTLE, PLACE_BOTTLE, PICK_TOTE, CARRY, PLACE_TOTE)]
)
def test_saved_transfer_routines_follow_measured_skill_boundaries(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, steps: tuple[Action, ...]
) -> None:
    now = 10.13
    monkeypatch.setattr(packing_control, "time", SimpleNamespace(perf_counter=lambda: now))
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    provider = packing_control.PackingReference(PackingActions(POLICY, "1" * 64, inputs))
    odom = Odometry(ts=now, frame_id="workspace")
    odom.position.z = 0.78
    provider.observe(
        BodyState(
            now, odom, np.zeros(29), np.zeros(29), 0.0, (1.0, 1.0), None, 1, None, np.zeros(29)
        )
    )
    menu = provider.action_context()
    assert [(o.verb, o.target) for o in menu.offers[:2]] == [
        ("load", "bin"),
        ("deliver", "counter"),
    ]
    skills = ContextualSkills(routines=tmp_path)
    skills._provider = provider
    for port in [*skills.inputs, *skills.outputs]:
        skills.set_transport(port, LocalTransport())
    pose = standing()
    try:
        recipe = [step.model_dump() for step in steps]
        key = skills.save_routine("Transfer", recipe)["id"]
        assert Routine.model_validate_json((tmp_path / f"{key}.json").read_bytes()).steps == steps
        job = skills.run_routine(key, menu.revision, targets=[step.target for step in steps])
        report = skills.step_run(job, observe=False, timeout_s=2.0)
        executions = []
        for step in steps:
            active = provider.action_context().current
            assert active and active.action == step and active.state == "running"
            run = provider.execution
            assert run is not None
            executions.append(run.execution_id)
            now = _until_choice(run, pose)
            report = skills.step_run(job, observe=True, timeout_s=2.0)
        assert report["state"] == "succeeded"
        assert [row["action"] for row in report["results"]] == recipe
        assert len({row["id"] for row in report["results"]}) == len(steps)
        assert len(set(executions)) == 2  # one continuous program per grasp
        assert provider.action_context().state == "delivered"
    finally:
        skills.stop()


def test_narrow_loaded_grasp_survives_until_the_jaws_actually_close() -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    pose = standing()
    program = owner.prepare(PICK_BOTTLE, 10.13, pose)
    run = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution = run
    now = _until_choice(run, pose)
    for shaft in (2.12, 2.118, 2.115, 2.113, 2.110, 2.103):
        now += 0.02
        inputs.hand(0, now, motor(now, "left", shaft, -0.317))
        run.advance(now, pose)
    held = owner.context(now, None, pose)
    held.resolve(PLACE_BOTTLE, held.revision)
    assert run.running and held.possession and held.possession.state == "held"

    for _ in range(6):
        now += 0.02
        inputs.hand(0, now, motor(now, "left", 0.481, -0.317))
        run.advance(now, pose)
    lost = owner.context(now, None, pose)
    assert lost.possession and lost.possession.state == "lost"
    assert "shaft 0.481 rad, effort -0.317" in str(run.reason)


def test_slip_during_choice_revokes_placement_and_keeps_pickup_receipt() -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    pose = standing()
    program = owner.prepare(PICK_BOTTLE, 10.13, pose)
    run = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution = run
    now = _until_choice(run, pose)
    picked = owner.context(now, None, pose)
    picked.resolve(PLACE_BOTTLE, picked.revision)
    for dt in (0.02, 0.08, 0.12):
        _hands(inputs, now + dt)
        run.advance(now + dt, pose)
    lost = owner.context(now + 0.12, None, pose)
    assert lost.current == picked.current
    assert lost.possession and lost.possession.state == "lost"
    assert lost.state == "interrupted" and run.state == "cancelled"
    with pytest.raises(ValueError, match="lost blocked jaw"):
        lost.resolve(PLACE_BOTTLE, lost.revision)


def _interrupted_pickup(
    phase: str, reason: str = "Operator stopped motion"
) -> tuple[PackingActions, str]:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    original = owner.context(10.13, None).revision
    program = owner.prepare(LOAD, 10.13, standing())
    assert isinstance(program, PackingProgram)
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == phase)
    pose = standing()
    pose.positions[[4, 5, 1]] = program.stages[program.index].target.positions
    pose.orientations[[4, 5, 1]] = program.stages[program.index].target.orientations
    program.correct(20, pose)
    owner.execution = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution.cancel(reason, 20.0)
    return owner, original


@pytest.mark.parametrize("phase", ["raise", "over", "lower", "close"])
def test_return_to_ready_requires_own_motion_and_new_inventory(phase: str) -> None:
    owner, original = _interrupted_pickup(phase)
    inputs = owner.feedback
    before = owner.current
    assert before and before.state == "cancelled"
    assert owner.execution and isinstance(owner.execution.program, PackingProgram)
    initial = owner.execution.program.last_pose
    _hands(inputs, 25.0, closed=phase == "close")
    # The grasp hides the bottle until after withdrawal.
    context = owner.context(25.01, None)
    context.resolve(RECOVER, context.revision)
    with pytest.raises(ValueError):
        context.resolve(LOAD, context.revision)
    program = owner.prepare(RECOVER, 25.01, initial)
    assert isinstance(program, PackingRecovery)
    run = ProgramExecution(program, "workspace", 25.01, owner.digest)
    owner.execution = run
    assert owner.current and owner.current.id != before.id
    # Release in place, keeping the wrist reference unchanged until measured open.
    assert run.advance(25.02, initial) is None
    assert program.openings == (1, 1)
    assert run.advance(25.04, initial) is None
    assert run.running
    poses = initial
    updates = []
    now = 25.04
    for i in range(1, 750):
        now = 25.04 + i * 0.02
        _hands(inputs, now)
        if program.phase == "return" and now > program.reference_end:
            inputs.count(now, observed(now))
        move = run.advance(now, poses)
        if move is not None:
            poses = standing()
            poses.positions[[4, 5, 1]] = move.target.positions
            poses.orientations[[4, 5, 1]] = move.target.orientations
            updates.append(move.target)
        if not run.running:
            break
    assert run.state == "completed", run.reason
    if phase in ("lower", "close"):
        assert updates[0].positions[0, 2] >= initial.positions[4, 2] + 0.12
        np.testing.assert_allclose(updates[0].positions[0, :2], initial.positions[4, :2])
    np.testing.assert_allclose(updates[-1].positions, standing().positions[[4, 5, 1]])
    recovered = owner.context(now, None)
    assert recovered.current and recovered.current.action == RECOVER
    assert recovered.current.state == "succeeded"
    assert recovered.state == "ready"
    recovered.resolve(LOAD, recovered.revision)
    with pytest.raises(ValueError):
        recovered.resolve(DELIVER, recovered.revision)
    with pytest.raises(ValueError, match="expired"):
        recovered.resolve(LOAD, original)


@pytest.mark.parametrize(
    ("phase", "reason"),
    [
        ("lift", "Operator stopped motion"),
        ("move", "Operator stopped motion"),
        ("set", "Operator stopped motion"),
        ("close", "Operator gripper takeover"),
        ("close", "Gripper feedback expired"),
    ],
)
def test_return_excludes_suspended_load_takeover_and_failures(phase: str, reason: str) -> None:
    owner, _ = _interrupted_pickup(phase, reason)
    _hands(owner.feedback, 20.1, closed=True)
    context = owner.context(20.1, None)
    assert all(offer.reason for offer in context.offers)
    with pytest.raises(ValueError):
        context.resolve(RECOVER, context.revision)


def test_return_revalidates_both_hands_and_interrupted_pose() -> None:
    owner, _ = _interrupted_pickup("close")
    for t in (20.05, 20.17):
        owner.feedback.count(t, observed(t))
    stale = owner.context(20.18, None)
    with pytest.raises(ValueError, match="Dex1"):
        stale.resolve(RECOVER, stale.revision)
    _hands(owner.feedback, 20.18, closed=True)
    with pytest.raises(ValueError, match="moved"):
        owner.prepare(RECOVER, 20.19, standing())
    assert owner.execution and isinstance(owner.execution.program, PackingProgram)
    start = owner.execution.program.last_pose
    run = ProgramExecution(owner.prepare(RECOVER, 20.19, start), "workspace", 20.19, owner.digest)
    owner.execution = run
    now = 20.19
    for i in range(1, 111):
        now = 20.19 + i * 0.02
        _hands(owner.feedback, now, closed=True)
        assert run.advance(now, start) is None
        if not run.running:
            break
    assert run.state == "cancelled" and "open" in str(run.reason)
    assert all(offer.reason for offer in owner.context(now, None).offers)


@pytest.mark.parametrize(("axis", "distance"), [(0, 0.025), (1, -0.024), (2, 0.014)])
def test_return_refuses_to_open_off_the_observed_pickup(axis: int, distance: float) -> None:
    owner, _ = _interrupted_pickup("close")
    assert owner.execution and isinstance(owner.execution.program, PackingProgram)
    stopped = owner.execution.program.last_pose
    _hands(owner.feedback, 20.10, closed=True)
    shifted = KeypointPoses(stopped.positions.copy(), stopped.orientations.copy())
    shifted.positions[4, axis] += distance
    with pytest.raises(ValueError, match="observed pickup"):
        owner.prepare(RECOVER, 20.11, shifted)
    # Loss of support between selection and the first tick also has to cancel.
    run = ProgramExecution(owner.prepare(RECOVER, 20.11, stopped), "workspace", 20.11, owner.digest)
    assert run.advance(20.12, shifted) is None
    assert run.state == "cancelled" and "observed pickup" in str(run.reason)


@pytest.mark.parametrize(
    "scenario", ["missing", "full", "wrong_position", "hand_closed", "cancelled"]
)
def test_failed_return_keeps_pickup_disabled(scenario: str) -> None:
    owner, _ = _interrupted_pickup("raise")
    assert owner.execution and isinstance(owner.execution.program, PackingProgram)
    stopped = owner.execution.program.last_pose
    _hands(owner.feedback, 20.10)
    program = owner.prepare(RECOVER, 20.11, stopped)
    run = ProgramExecution(program, "workspace", 20.11, owner.digest)
    owner.execution = run
    assert run.advance(20.12, stopped) is None
    _hands(owner.feedback, 20.14)
    assert run.advance(20.15, stopped) is None
    _hands(owner.feedback, 20.17)
    assert run.advance(20.18, stopped) is not None
    assert program.phase == "return"
    now = 20.18
    for i in range(1, 320):
        now = 20.18 + i * 0.02
        _hands(owner.feedback, now, closed=scenario == "hand_closed")
        if scenario != "missing" and now > program.reference_end:
            owner.feedback.count(now, observed(now, full=scenario == "full"))
        if scenario == "cancelled":
            run.cancel("Operator stopped motion", now)
        pose = standing()
        if scenario == "wrong_position":
            pose.positions[5, 0] += 0.1
        assert run.advance(now, pose) is None
        if not run.running:
            break
    assert run.state == "cancelled"
    assert owner.current and owner.current.state == (
        "cancelled" if scenario == "cancelled" else "failed"
    )
    menu = owner.context(now, None)
    message = "Press Home" if scenario == "cancelled" else "Restart Stack"
    assert all(offer.reason and message in offer.reason for offer in menu.offers)
    with pytest.raises(ValueError):
        menu.resolve(LOAD, menu.revision)


def test_return_cannot_release_an_unexpected_or_second_grasp() -> None:
    owner, _ = _interrupted_pickup("lower")
    _hands(owner.feedback, 21, closed=True)
    blocked = owner.context(21, None)
    with pytest.raises(ValueError, match="Check both grippers"):
        blocked.resolve(RECOVER, blocked.revision)
    owner.feedback.hands(22, motor(22, "left", 5.4, 0), motor(22, "right", 2.64, -0.31))
    blocked = owner.context(22, None)
    with pytest.raises(ValueError, match="Check both grippers"):
        blocked.resolve(RECOVER, blocked.revision)


@pytest.mark.parametrize("stage", ["open", "clear", "withdraw", "return"])
def test_home_can_resume_a_stopped_return_without_reaching_down_again(stage: str) -> None:
    owner, _ = _interrupted_pickup("close")
    pickup = owner.interrupted_pickup
    assert pickup
    pose = pickup.last_pose
    _hands(owner.feedback, 20.10, closed=True)
    first = owner.prepare_home(20.11, pose, pose, standing(), 0.25, 1)
    assert isinstance(first, PackingRecovery)
    run = ProgramExecution(first, "workspace", 20.11, owner.digest)
    owner.start_home(run)
    assert run.advance(20.12, pose) is None
    now = 20.12
    for _ in range(600):
        if first.phase == stage:
            break
        now += 0.02
        _hands(owner.feedback, now)
        goal = run.advance(now, pose)
        if goal:
            pose = standing()
            pose.positions[[4, 5, 1]] = goal.target.positions
            pose.orientations[[4, 5, 1]] = goal.target.orientations
            now += 0.02
            _hands(owner.feedback, now)
            run.advance(now, pose)
    assert first.phase == stage
    run.cancel("Operator stopped motion", now)
    assert all(o.reason for o in owner.context(now, None).offers)
    now += 0.14
    with pytest.raises(ValueError, match="expired"):
        owner.prepare_home(now, pose, pose, standing(), 0.25, 1)
    for offset in (0.02, 0.04, 0.06, 0.08):
        _hands(owner.feedback, now + offset)
    now += 0.09
    with pytest.raises(ValueError, match="moved"):
        moved = standing()
        moved.positions[0, 0] = 0.12
        owner.prepare_home(now, moved, moved, standing(), 0.25, 1)
    retry = owner.prepare_home(now, pose, pose, standing(), 0.25, 1)
    assert isinstance(retry, PackingRecovery)
    assert [s.name for s in retry.stages] == [s.name for s in first.stages[max(first.index, 0) :]]
    run2 = ProgramExecution(retry, "workspace", now, owner.digest)
    owner.start_home(run2)
    assert run2.execution_id != run.execution_id
    for _ in range(750):
        now += 0.02
        _hands(owner.feedback, now)
        if retry.phase == "return" and now > retry.reference_end:
            owner.feedback.count(now, observed(now))
        goal = run2.advance(now, pose)
        if goal:
            pose = standing()
            pose.positions[[4, 5, 1]] = goal.target.positions
            pose.orientations[[4, 5, 1]] = goal.target.orientations
        if not run2.running:
            break
    assert run2.state == "completed"
    assert owner.context(now, None).state == "ready"


def test_pickup_home_waits_through_opening_rebound_then_monitors_both_shafts() -> None:
    owner, _ = _interrupted_pickup("close")
    pickup = owner.interrupted_pickup
    assert pickup
    start = pickup.last_pose
    _hands(owner.feedback, 20.10, closed=True)
    offer = owner.context(20.11, None).offers[0]
    assert offer.verb == "recover" and offer.operator_rpc == "home_arms"
    program = owner.prepare_home(20.11, start, start, standing(), 0.25, 1)
    assert isinstance(program, PackingRecovery)
    run = ProgramExecution(program, "workspace", 20.11, owner.digest)
    owner.start_home(run)
    assert run.advance(20.12, start) is None
    # In the interrupted close the jaw passed 4.8 rad at speed, then rebounded.
    for stamp, value, velocity, effort in (
        (20.14, 4.806, 6.34, -0.041),
        (20.16, 4.918, 31.4, -0.178),
        (20.18, 4.884, -20.4, 0.183),
        (20.20, 5.11, 23.0, -0.211),
        (20.22, 5.4, 0.1, 0.0),
    ):
        left = motor(stamp, "left", value, effort)
        left.velocity = [velocity]
        owner.feedback.hands(stamp, left, motor(stamp, "right", 5.4, 0))
        assert run.advance(stamp, start) is None
        assert run.running and program.phase == "open"
    assert run.advance(20.27, start) is None  # Re-reading one pair is not confirmation.
    _hands(owner.feedback, 20.28)
    assert run.advance(20.28, start) is not None
    assert program.phase == "clear"
    _hands(owner.feedback, 20.30, closed=True)
    assert run.advance(20.30, start) is None
    assert run.state == "cancelled" and "unloaded" in str(run.reason)


def test_empty_home_uses_measured_heading_and_stance_without_inventory_or_release() -> None:
    owner = PackingActions(POLICY, "1" * 64, PackingFeedback(SITE))
    actual = standing()
    neutral = standing()
    neutral.positions[:] -= neutral.positions[0].copy()
    neutral.positions[4:6] = [[0.04, 0.23, -0.21], [0.04, -0.23, -0.21]]
    turn = Rotation.from_euler("z", 1.2)
    root = np.array([3.2, -1.5, 0.78])
    actual.positions[:] = turn.apply(actual.positions - actual.positions[0]) + root
    actual.orientations[:] = turn.as_quat(scalar_first=True)
    with pytest.raises(ValueError, match="expired"):
        owner.prepare_home(10, actual, actual, neutral, 0.25, 1.0)
    _hands(owner.feedback, 10.01, closed=True)
    with pytest.raises(ValueError, match="under load"):
        owner.prepare_home(10.02, actual, actual, neutral, 0.25, 1.0)
    _hands(owner.feedback, 10.03)
    program = owner.prepare_home(10.04, actual, actual, neutral, 0.25, 1.0)
    assert isinstance(program, ArmHome) and not program.controls_grippers
    assert program.stages[0].name == "withdraw"
    target = program.stages[-1].target
    np.testing.assert_allclose(target.positions, turn.apply(neutral.positions[[4, 5, 1]]) + root)
    run = ProgramExecution(program, "workspace", 10.04, owner.digest)
    revision = owner.context(10.04, None).revision
    owner.start_home(run)
    assert owner.context(10.04, None).revision != revision
    assert owner.execution is None and owner.current is None
    for tick in range(1, 1000):
        now = 10.04 + tick * 0.02
        _hands(owner.feedback, now)
        move = run.advance(now, actual)
        if move is not None:
            assert move.walk is None
            actual.positions[[4, 5, 1]] = move.target.positions
            actual.orientations[[4, 5, 1]] = move.target.orientations
        if not run.running:
            break
    assert run.state == "completed"
    np.testing.assert_allclose(actual.positions[0], root)
    assert owner.current is None


@pytest.mark.parametrize("phase", ["lift", "move", "set"])
def test_home_after_a_drop_uses_measured_empty_hands(phase: str) -> None:
    owner, _ = _interrupted_pickup(phase)
    _hands(owner.feedback, 20.10)
    program = owner.prepare_home(20.11, standing(), standing(), standing(), 0.25, 1.0)
    assert isinstance(program, ArmHome) and not program.controls_grippers
    run = ProgramExecution(program, "workspace", 20.11, owner.digest)
    owner.start_home(run)
    assert owner.home is run


def test_delivery_from_home_first_clears_the_rim_and_keeps_the_normal_approach() -> None:
    owner = PackingActions(POLICY, "1" * 64, PackingFeedback(SITE))
    for stamp in (10, 10.12):
        owner.feedback.count(stamp, observed(stamp, full=True))
    normal = owner.prepare(DELIVER, 10.14, standing())
    lowered = standing()
    lowered.positions[4:6, 2] = 0.51
    after_home = owner.prepare(DELIVER, 10.15, lowered)
    assert normal.stages[0].name == "tote_over"
    first = after_home.stages[0]
    assert first.name == "raise" and first.opening
    # A vertical lift folds the elbow against the shoulder. Sweep out to
    # either side and keep the open fingers on the aisle side of the bench.
    np.testing.assert_allclose(
        first.target.positions[:2, :2] - lowered.positions[0, :2], [[0.05, 0.30], [0.05, -0.30]]
    )
    assert np.min(first.target.positions[:2, 2]) > SITE.source.height + SITE.tote_m[2]
    for stage, original in zip(after_home.stages[1:], normal.stages, strict=True):
        assert (stage.duration, stage.opening) == (original.duration, original.opening)
        np.testing.assert_allclose(stage.target.positions, original.target.positions)
        np.testing.assert_allclose(stage.target.orientations, original.target.orientations)


def test_tote_consensus_rejects_bad_latest_measurement_and_recovers() -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t))
    inputs.count(10.24, observed(10.24, displacement=0.022))
    with pytest.raises(ValueError, match="consistent"):
        inputs.stock(10.25, "ready")
    inputs.count(10.36, observed(10.36))
    item = inputs.stock(10.37, "ready")
    assert item.bottle is not None
    np.testing.assert_allclose(item.bottle, [-0.4, -0.25, 0.75])
    with pytest.raises(ValueError, match="capture"):
        inputs.count(10.4, observed(10.36))
    with pytest.raises(ValueError, match="recent"):
        inputs.stock(11.25, "ready")


def test_occupied_insertion_cannot_be_authorized_by_the_count() -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        # One bottle straddles the last two cells, obstructing both.
        packed = (
            (-0.4937, 0.084),
            (-0.4163, 0.084),
            (-0.4937, 0.0),
            (-0.4163, 0.0),
            (-0.455, -0.084),
        )
        inputs.count(t, replace(observed(t), packed=packed))
    with pytest.raises(ValueError, match="vacant"):
        inputs.stock(1.13, "ready")


def test_off_center_crown_cannot_reopen_the_same_pocket() -> None:
    stock = packing.Stock(np.array([0.0, 0.0, 0.75]), np.array([-0.10, -0.24, 0.75]))
    # Each pump belongs to one rear slot. The third crown leans over the
    # midpoint between the columns and is >45 mm from its nominal center.
    packed = np.array([[-0.038, -0.082], [-0.038, 0.091], [-0.001, 0.027]])
    for points in (packed, packed[::-1]):
        assert packing._vacancy(stock, points).pocket == (0.0387, -0.084, 0.007)


def test_middle_insertion_uses_the_measured_gap_in_the_rotated_tote() -> None:
    stock = packing.Stock(
        np.array([-0.45, 0.1, 0.75]), np.array([-0.61, -0.18, 0.75]), yaw_rad=0.28, loose_count=1
    )
    packed = np.vstack(
        [
            stock.in_survey(np.array([x, y, 0.007]))[:2]
            for x, y in (
                (-0.0387, 0.084),
                (-0.0387, -0.084),
                (-0.0387, 0),
                (0.0387, -0.043),
                (0.0387, 0.095),
            )
        ]
    )
    loaded = packing._vacancy(stock, packed)
    assert loaded.pocket == (0.0387, 0.0, 0.007)
    np.testing.assert_allclose(loaded.pocket_center, [0.0387, 0.026, 0.007])
    assert (
        np.min(np.linalg.norm(packed - loaded.in_survey(loaded.pocket_center)[:2], axis=1)) >= 0.045
    )


def test_six_loads_seat_the_far_column_before_closing_the_front() -> None:
    inputs = PackingFeedback(SITE)
    # The closest loose bottle alternates between the right and left wrists.
    loose = tuple((x, y) for x in (-0.40, -0.50, -0.60) for y in (0.25, -0.25))
    packed: list[tuple[float, float]] = []
    order = (
        (-0.0387, 0.084),
        (-0.0387, -0.084),
        (-0.0387, 0.0),
        (0.0387, -0.084),
        (0.0387, 0.084),
        (0.0387, 0.0),
    )
    for i, (x, y) in enumerate(order):
        for t, step in ((i + 1.0, -1), (i + 1.12, 1)):
            inputs.count(
                t, replace(observed(t), packed=tuple(packed[::step]), loose=loose[i:][::step])
            )
        stock = inputs.stock(i + 1.13, "ready")
        assert stock.bottle == pytest.approx((*loose[i], 0.75))
        assert stock.pocket == pytest.approx((x, y, 0.007))
        packed.append((-0.455 + x, y))


@pytest.mark.parametrize("x", (-0.0387, 0.0387))
@pytest.mark.parametrize("y", (-0.084, 0.0, 0.084))
@pytest.mark.parametrize("side", (-1, 1))
def test_last_bottle_uses_the_actual_empty_cell_in_the_measured_rim(
    x: float, y: float, side: int
) -> None:
    inputs = PackingFeedback(SITE)
    turn = Rotation.from_euler("z", 0.14)
    packed = []
    for dx in (-0.0387, 0.0387):
        for dy in (-0.084, 0.0, 0.084):
            if (dx, dy) != (x, y):
                # A seat shifted 15 mm towards the opening may be close
                # to the biased wrist reference but is clear of the pocket.
                settle = side * -0.015 if dy == y else 0.0
                point = turn.apply([dx + settle, dy, 0.0])
                packed.append((-0.455 + point[0], point[1]))
    for t in (1.0, 1.12):
        view = observed(t)
        frame = view.container.to_matrix()
        frame[:3, :3] = turn.as_matrix() @ frame[:3, :3]
        rim = Transform.from_matrix(frame, frame_id="survey", child_frame_id="bin", ts=t)
        inputs.count(
            t, replace(view, container=rim, packed=tuple(packed), loose=((-0.40, side * 0.25),))
        )
    stock = inputs.stock(1.13, "ready")
    assert stock.pocket == pytest.approx((x, y, 0.007))
    bias_x, bias_y = (0.0137, 0.004) if side > 0 else (-0.0237, 0.008)
    assert stock.insertion == pytest.approx(
        stock.tote + turn.apply([x + bias_x, y + bias_y, 0.007])
    )


@pytest.mark.parametrize("yaw", [0.0, 0.28])
def test_each_rim_pinch_follows_its_own_observed_gap(yaw: float) -> None:
    site = SITE.model_copy(update={"tote_m": (0.2978, 0.1974, 0.1185)})
    policy = POLICY.model_copy(
        update=dict(
            pinch_along_m=0.012, pinch_pitch_deg=56.0, pinch_yaw_deg=-19.0, rim_opening=0.23
        )
    )
    stock = packing.Stock(np.array([-0.5, 0.1, 0.75]), None, yaw)
    # Right pump blocks the inside finger. Left pair leaves the nominal jaw clear.
    local = np.array(
        [[-0.036, -0.090, 0], [0.050, -0.101, 0], [-0.033, 0.071, 0], [0.041, 0.102, 0]]
    )
    packed = tuple((x, y) for x, y, _ in stock.in_survey(local))
    view = replace(observed(1.0, full=True), packed=packed)
    loaded = replace(stock, view=view)
    grip = packing._rim_pinches(site, policy, loaded)
    expected = stock.in_survey(
        np.array(
            [[0.007, -0.1469, policy.pinch_height_m], [-0.01226365, 0.1469, policy.pinch_height_m]]
        )
    )
    np.testing.assert_allclose(grip, expected, atol=1e-7)
    # Without a pair on that end, a single detection supplies no gap.
    one_end = replace(stock, view=replace(view, packed=packed[:3]))
    partial = packing._rim_pinches(site, policy, one_end)
    np.testing.assert_allclose(partial[0], grip[0])
    np.testing.assert_allclose(partial[1], packing._rim_pinches(site, policy, stock)[1])


def test_grip_needs_fresh_independent_shafts_and_closing_force() -> None:
    inputs = PackingFeedback(SITE)
    left = motor(1.0, "left", 2.63, -0.25)
    right = motor(1.0, "right", 5.4, 0.0)
    inputs.hands(1.0, left, right)
    assert inputs.held(1.03, bottle=True)
    assert not inputs.held(1.03, bottle=False)
    with pytest.raises(ValueError, match="repeated"):
        inputs.hands(1.03, left, right)
    with pytest.raises(ValueError, match="expired"):
        inputs.held(1.09, bottle=True)
    for i, angle, force, held in [
        (1, 0.5, -0.3, False),
        (2, 1.1, 0.0, False),
        (3, 1.2, -0.12, True),
        (4, 0.54, -0.20, True),  # Narrow rim with both pads loaded during lift.
        (5, 0.54, 0.0, False),
        (6, packing._DEX.command_closed_rad, -0.20, False),
    ]:
        now = 1 + i * 0.12
        inputs.hands(now, motor(now, "left", 1.3, -0.25), motor(now, "right", angle, force))
        assert inputs.held(now, bottle=False) == held


def test_clearance_rejects_unsynchronized_or_old_views() -> None:
    feedback = PackingFeedback(SITE)
    feedback.gap(1.0, RimClearance(1.0, (-0.45, 0.0), 0.13, 0.002, (0.01, -0.02)))
    with pytest.raises(ValueError, match="two fresh"):
        feedback.clearance(1.02)
    with pytest.raises(ValueError, match="repeated"):
        feedback.gap(1.04, RimClearance(1.0, (-0.45, 0.0), 0.13, 0.002, (0.01, -0.02)))
    feedback.gap(1.12, RimClearance(1.12, (-0.45, 0.0), 0.11, 0.002, (0.01, -0.02)))
    assert feedback.clearance(1.13)[1] == pytest.approx(0.12)
    np.testing.assert_allclose(feedback.clearance(1.13)[0], (-0.44, -0.02))
    np.testing.assert_allclose(feedback.clearance(1.13, at_grip=True)[0], (-0.45, 0.0))
    with pytest.raises(ValueError, match="two fresh"):
        feedback.clearance(1.6)


@pytest.mark.parametrize("inset,lean", [(0.0, 0.0), (0.035, 0.105)])
def test_opposing_tables_turn_keeps_hand_relation_and_support(inset: float, lean: float) -> None:
    walk = OpposingTables(
        steps=16,
        turn_first=0.4,
        straight_steps=2,
        hand_sway_fraction=0,
        carry_inset_m=inset,
        lean_back_rad=lean,
    )
    start = standing()
    goal = np.array([-0.94, 0.0])
    ref = walk.reference(start, goal)
    assert ref.duration == walk.duration
    np.testing.assert_allclose(ref.positions[0], start.positions, atol=1e-10)
    moving = np.linalg.norm(np.diff(ref.positions[:, 2:4], axis=0), axis=-1) > 1e-6
    assert moving.sum(axis=1).max() == 1
    np.testing.assert_allclose(ref.positions[-1, 2:4, :2].mean(axis=0), goal, atol=0.001)
    wrist = Rotation.from_quat(ref.orientations[:, 4].copy(), scalar_first=True)
    rigid = wrist.inv().apply(ref.positions[:, 5] - ref.positions[:, 4])
    np.testing.assert_allclose(np.diff(rigid, axis=0), 0.0, atol=1e-12)
    np.testing.assert_allclose(wrist[-1].apply([1, 0, 0]), [-1, 0, 0], atol=1e-10)
    with pytest.raises(ValueError, match="opposite"):
        walk.reference(start, -goal)
    with pytest.raises(ValueError, match="Too few steps"):
        OpposingTables(steps=12, straight_steps=4)


def test_site_describes_measured_geometry_before_a_pickup_is_planned() -> None:
    # A distant floor mark may need an approach. Grasp feasibility is
    # determined from actual observations, not the original test fixture.
    for size, mark in [((0.2978, 0.1974, 0.1185), (0.0, 0.0)), ((0.3, 0.2, 0.17), (1.0, 0.0))]:
        site = PackingSite.model_validate(
            {
                **SITE.model_dump(),
                "tote_m": size,
                "mark_xy_m": mark,
                "source": replace(SITE.source, height=0.725),
            }
        )
        assert site.source.height == 0.725
        assert site.mark_xy_m == mark and site.tote_m == size


@pytest.mark.parametrize(
    "change", [{"goal_xy_m": (0, 0)}, {"tote_m": (0.3, 0.2, -0.17)}, {"mark_xy_m": (1.3, 0.0)}]
)
def test_preflight_refuses_incompatible_setup(change: dict[str, tuple[float, ...]]) -> None:
    with pytest.raises(ValueError):
        PackingSite.model_validate({**SITE.model_dump(), **change})


@pytest.mark.parametrize("which_end", [-1, 1])
def test_rim_frame_ambiguity_preserves_insert_and_pinch(which_end: int) -> None:
    inputs = PackingFeedback(SITE)
    for t in (2.0, 2.14):
        seen = observed(t)
        matrix = seen.container.to_matrix()
        matrix[:3, :3] = Rotation.from_euler("z", which_end * np.pi / 2 + 0.048).as_matrix()
        changed = Transform.from_matrix(matrix, frame_id="survey", child_frame_id="bin", ts=t)
        inputs.count(t, replace(seen, container=changed))
    stock = inputs.stock(2.15, "ready")
    assert stock.yaw_rad == pytest.approx(0.048)
    left, right = stock.in_survey(np.array([[0, -0.14, 0.08], [0, 0.14, 0.08]]))
    assert left[0] > right[0] + 0.012
    assert np.linalg.norm(left - right) == pytest.approx(0.28)


def test_release_requires_both_width_and_unloading() -> None:
    inputs = PackingFeedback(SITE)
    right = motor(1.0, "right", 2.92, 0.0)
    inputs.hands(1.0, motor(1.0, "left", 2.94, 0.195), right)
    assert not inputs.held(1.02, bottle=False, released=True)
    inputs.hands(1.04, motor(1.04, "left", 3.34, 0.005), motor(1.04, "right", 3.34, 0.005))
    assert inputs.held(1.05, bottle=False, released=True)


def test_load_moves_towards_torso_only_in_transit() -> None:
    goal = np.array([-0.94, 0.0])
    original = OpposingTables().reference(standing(), goal)
    compact = OpposingTables(carry_inset_m=0.035, lean_back_rad=0.105).reference(standing(), goal)
    np.testing.assert_allclose(compact.positions[[0, -1]], original.positions[[0, -1]], atol=1e-12)
    np.testing.assert_allclose(
        compact.orientations[[0, -1]], original.orientations[[0, -1]], atol=1e-12
    )
    np.testing.assert_array_equal(compact.positions[:, :4], original.positions[:, :4])
    np.testing.assert_array_equal(compact.orientations[:, 2:], original.orientations[:, 2:])
    t = len(original.positions) // 2
    delta = compact.positions[t, 4] - original.positions[t, 4]
    torso = Rotation.from_quat(original.orientations[t, 1].copy(), scalar_first=True)
    np.testing.assert_allclose(torso.inv().apply(delta), [-0.035, 0, 0], atol=1e-10)


def test_support_subtracts_estimate_exactly_once_and_limits_feedback() -> None:
    measured, speed = np.zeros(2), np.array([-0.1, 0.2])
    command = MotorTargets(
        np.array([0.7, 0.9]), np.zeros(2), np.zeros(2), np.array([10.0, 30.0]), np.ones(2)
    )
    bounds = np.array([[-1.0, 1.0], [-1.0, 1.0]])
    out = _project(command, measured, speed, np.array([6.0, 2.0]), bounds, 10 * bounds)
    # First equilibrium is exactly preserved. Only the second would exceed the actuator rating.
    np.testing.assert_allclose(out.q[0], 0.1)
    np.testing.assert_allclose(out.tau, [6.0, 2.0])
    np.testing.assert_allclose(
        out.kp * (out.q - measured) + out.kd * (out.dq - speed) + out.tau, [7.1, 10.0]
    )
    np.testing.assert_array_equal(command.q, [0.7, 0.9])
    np.testing.assert_array_equal(out.kp, command.kp)
    np.testing.assert_allclose(out.q[1], (10.0 + 0.2 - 2.0) / 30.0)
    with pytest.raises(ValueError, match="No setpoint satisfies joint travel and effort"):
        _project(command, measured, np.full(2, -40.0), np.zeros(2), bounds, 10 * bounds)
    with pytest.raises(ValueError, match="No setpoint satisfies joint travel and effort"):
        _project(command, measured, np.full(2, np.nan), np.zeros(2), bounds, 10 * bounds)


@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_support_redistributes_effort_at_joint_limits(sign: float) -> None:
    position = sign * np.array([0.213, 0.0])
    velocity = sign * np.array([0.0, -2.97])
    travel = np.array([[-0.52, 0.52], [-0.52, 0.52]])
    efforts = np.tile([-35.0, 35.0], (2, 1))
    command = MotorTargets(
        sign * np.array([-0.52, 0.52]),
        np.zeros(2),
        sign * np.array([-17.0, 21.425]),
        np.full(2, 28.5),
        np.full(2, 1.814),
    )
    out = _project(command, position, velocity, sign * np.array([-18.0, 12.0]), travel, efforts)
    np.testing.assert_allclose(out.q, sign * np.array([0.213, (35 - 1.814 * 2.97 - 33.425) / 28.5]))
    np.testing.assert_allclose(
        out.kp * (out.q - position) + out.kd * (out.dq - velocity) + out.tau,
        sign * np.array([-35.0, 35.0]),
    )
    assert np.all(np.abs(out.tau) <= 35.0)
    np.testing.assert_array_equal(out.kp, command.kp)
    np.testing.assert_array_equal(out.kd, command.kd)
    np.testing.assert_array_equal(out.dq, command.dq)


def test_support_only_changes_the_infeasible_split_in_a_mixed_command() -> None:
    # Only the first joint is at a travel stop. Preserve both requested torques.
    q = np.array([0.52, -0.4])
    command = MotorTargets(
        q, np.zeros(2), np.array([0.0, -5.0]), np.array([28.5, 80.0]), np.array([1.8, 2.0])
    )
    out = _project(
        command,
        q,
        np.array([0.0, -4.5]),
        np.array([-30.0, 0.0]),
        np.array([[-0.52, 0.52], [-1.0, 1.0]]),
        np.array([[-35.0, 35.0], [-5.0, 5.0]]),
    )
    np.testing.assert_allclose(out.q, [0.52, -0.4])
    np.testing.assert_array_equal(out.tau, [0.0, -5.0])


def test_static_support_is_yaw_invariant_and_requires_valid_imu() -> None:
    model = GravitySupport()
    q = np.zeros(29)
    q[[15, 22]] = -0.8
    forward = model.estimate(q, np.array([1.0, 0.0, 0.0, 0.0]))
    assert np.all(np.abs(forward[[4, 10]]) <= 12)
    assert np.all(np.abs(forward[[15, 22]]) > 1)
    np.testing.assert_allclose(
        forward, model.estimate(q, np.array([0.0, 0.0, 0.0, 1.0])), atol=1e-10
    )
    # Vary ankle pose between reads. Cached placements would put the next
    # pitch moment on a different foot even though the encoders repeat.
    changed = q.copy()
    changed[3] = 0.6
    model.estimate(changed, np.array([1.0, 0.0, 0.0, 0.0]))
    np.testing.assert_allclose(
        forward, model.estimate(q, np.array([1.0, 0.0, 0.0, 0.0])), atol=1e-10
    )
    with pytest.raises(ValueError, match="unit quaternion"):
        model.estimate(q, np.zeros(4))


def worktops(start: float, end: float) -> FloatArray:
    samples = [(i, j) for i in (0.08, 0.26, 0.44) for j in (-0.46, -0.41, 0.4, 0.5)]
    # Include a raised patch around the starting tote. Ignore it for registration.
    stable = [
        [b.x[0] + x, y, h]
        for b, h in [(SITE.source, start), (SITE.destination, end)]
        for x, y in samples
    ]
    return np.array([*stable, *([[-0.45, 0.0, start + 0.009]] * 128)], dtype=float)


def test_lidar_confirms_both_prior_heights_before_inventory_and_locks_them() -> None:
    feedback = PackingFeedback(SITE, register_heights=True)
    cloud = worktops(0.762, 0.775)
    for i in range(23):
        feedback.scan(i / 25, cloud)
    assert feedback.site == SITE
    with pytest.raises(ValueError, match="both registered"):
        feedback.stock(1.0, "ready")
    feedback.scan(23 / 25, cloud)
    assert feedback.site.source == replace(SITE.source, height=0.762)
    assert feedback.site.destination == replace(SITE.destination, height=0.775)
    assert feedback.site.mark_xy_m == SITE.mark_xy_m
    assert feedback.site.goal_xy_m == SITE.goal_xy_m
    assert SITE.source.height == 0.75
    with pytest.raises(ValueError, match="closed"):
        feedback.scan(24 / 25, cloud)


@pytest.mark.parametrize(
    "bad,reason",
    [
        ("missing", "Too little"),
        ("duplicate", "discontinuous"),
        ("gap", "discontinuous"),
        ("offset", "20 mm"),
        ("drift", "disagree"),
        ("slope", "surveyed level"),
    ],
)
def test_unconfirmed_landing_surface_blocks_before_bottle_pickup(bad: str, reason: str) -> None:
    feedback = PackingFeedback(SITE, register_heights=True)
    assert feedback.survey
    for i in range(24):
        stamp = i / 25
        if bad == "duplicate" and i == 12:
            stamp -= 0.04
        if bad == "gap" and i == 12:
            stamp += 0.12
        z = 0.816 if bad == "offset" else (0.796 if bad == "drift" and i >= 12 else 0.79)
        cloud = worktops(0.75, z)
        if bad == "missing":
            cloud = cloud[cloud[:, 0] < 0]
        if bad == "slope":
            cloud[cloud[:, 0] > 0, 2] += 0.016 * (cloud[cloud[:, 0] > 0, 0] - 1.46)
        feedback.scan(stamp, cloud)
        if not feedback.survey.pending:
            break
    assert feedback.site == SITE
    with pytest.raises(ValueError, match=reason):
        feedback.stock(1.0, "ready")


@pytest.mark.parametrize(
    ("shaft", "effort", "held"),
    [
        (2.11018, -0.31, True),  # narrow pinch during transfer
        (2.10342, -0.31, True),
        (2.64, -0.31, True),
        (3.85, -0.31, True),
        (4.88945, -0.31, False),  # over-wide pinch on a tilted bottle
        (3.85, 0.0, False),
        (2.11, 0.12, False),
        (0.4811, -0.31, False),  # dropped bottle
        (0.5, -0.31, False),
        (5.4, -0.31, False),
    ],
)
def test_blocked_bottle_grasp_depends_on_stroke_and_load(
    shaft: float, effort: float, held: bool
) -> None:
    feedback = PackingFeedback(SITE)
    feedback.hands(12.0, motor(12.0, "left", shaft, effort), motor(12.0, "right", 5.4, 0))
    assert feedback.held(12.0, bottle=True) is held


def test_home_during_raise_uses_current_stance_after_planner_resumes() -> None:
    owner, _ = _interrupted_pickup("raise")
    pose = standing()
    pose.positions[4:, 0] += 0.12
    # Positive effort against the outside of an open finger is not a pinch.
    owner.feedback.hands(20.10, motor(20.10, "left", 5.38, 0.107), motor(20.10, "right", 5.4, 0))
    program = owner.prepare_home(20.11, pose, pose, standing(), 0.25, 1.0)
    assert isinstance(program, ArmHome) and not program.controls_grippers
    run = ProgramExecution(program, "workspace", 20.11, owner.digest)
    owner.start_home(run)
    assert run.advance(20.12, pose) is not None
    run.state = "completed"
    run.finished_at = 20.25
    assert owner.interrupted_pickup is None
    assert owner.repositioned
    _hands(owner.feedback, 20.26)
    with pytest.raises(ValueError, match="views"):
        owner.prepare(LOAD, 20.27, standing())
    for stamp in (20.32, 20.44):
        owner.feedback.count(stamp, observed(stamp))
    _hands(owner.feedback, 20.45)
    context = owner.context(20.46, None, standing())
    assert context.state == "ready"
    context.resolve(LOAD, context.revision)


@pytest.mark.parametrize("loading", [False, True])
@pytest.mark.parametrize("after_step", [False, True])
def test_approach_depends_on_both_targets_not_distance_to_mark(
    after_step: bool, loading: bool
) -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t, full=not loading))
    # Offset laterally by more than the nominal station tolerance. Both
    # targets are still inside the arm's arc.
    actual = _approaching(0.0, 0.0, 0.081)
    ready = PackingApproach.plan(inputs, 10.13, loading, actual, require_inventory=after_step)
    assert ready.stock is not None and not ready.stages
    farther = _approaching(0.0, -0.15, 0.081)
    move = PackingApproach.plan(inputs, 10.13, loading, farther, require_inventory=after_step)
    assert [s.name for s in move.stages] == ["steady", "align"]


def test_high_loaded_arrival_uses_fresh_rim_height_for_both_strokes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    owner = PackingActions(POLICY, "1" * 64, PackingFeedback(SITE))
    for stamp in (10, 10.12):
        owner.feedback.count(stamp, observed(stamp, full=True))
    program = owner.prepare(DELIVER, 10.14, standing())
    assert isinstance(program, PackingProgram)
    goal = SITE.goal_xy_m
    readings = iter(
        [(goal + np.array([0.055, -0.032]), 0.180), (goal + np.array([0.018, 0.006]), 0.102)]
    )

    def clearance(now: float, *, at_grip: bool) -> tuple[np.ndarray, float]:
        assert not at_grip
        return next(readings)

    monkeypatch.setattr(owner.feedback, "clearance", clearance)

    def stroke(phase: str) -> np.ndarray:
        program.index = next(i for i, s in enumerate(program.stages) if s.name == phase)
        program._check_effect(11.0)
        return program.placement_shift

    np.testing.assert_allclose(
        stroke("carry"),
        [0.055 * POLICY.landing_gain, -0.032 * POLICY.landing_gain, POLICY.descent_m - 0.18],
    )
    dx, dy = POLICY.landing_bias_m
    np.testing.assert_allclose(
        stroke("center"),
        [
            0.018 * POLICY.landing_gain - dx,
            0.006 * POLICY.landing_gain - dy,
            0.096 - 0.102 - POLICY.descent_m,
        ],
    )


def test_receiver_closes_the_observed_corner_gap_once_before_opening() -> None:
    feedback = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        feedback.count(t, observed(t, full=True))
    policy = POLICY.model_copy(update={"landing_bias_m": (0.012, -0.009)})
    owner = PackingActions(policy, "1" * 64, feedback)
    pose = standing()
    program = owner.prepare(PICK_TOTE, 10.13, pose)
    assert isinstance(program, PackingProgram)
    run = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution = run
    now = _until_choice(run, pose)
    owner.prepare(CARRY, now, pose)
    now = _until_choice(run, pose)
    owner.prepare(PLACE_TOTE, now, pose)

    def next_stroke(gap: float, drop: float) -> None:
        nonlocal now
        while run.running:
            now += 0.05
            feedback.hands(now, motor(now, "left", 1.2, -0.31), motor(now, "right", 1.2, -0.31))
            if program.needs_camera:
                feedback.gap(now, RimClearance(now, SITE.goal_xy_m, gap, 0.002, base_drop_m=drop))
            update = run.advance(now, pose)
            if update:
                pose.positions[[4, 5, 1]] = update.target.positions
                pose.orientations[[4, 5, 1]] = update.target.orientations
                return
        pytest.fail(f"Run ended before the next landing stroke: {run.reason}")

    next_stroke(0.08, 0.0)
    first = pose.positions[4:6].copy()
    previous = KeypointPoses(pose.positions.copy(), pose.orientations.copy())
    next_stroke(0.028, 0.016)
    assert program.phase == "place" and program.openings == (0.0, 0.0)
    segment = packing_control._grasp_segment(previous, program, 2.2, Rotation.identity())
    expected = first - [0, 0, 0.012]
    np.testing.assert_allclose(segment.window(segment.duration, [0]).positions[0, 4:6], expected)
    np.testing.assert_allclose(pose.positions[4:6], expected)

    next_stroke(0.026, 0.026)
    assert program.phase == "tote_release" and program.opening == 1.0
    np.testing.assert_allclose(pose.positions[4:6], expected)


def test_wrist_feedback_rotates_about_the_measured_pad_center() -> None:
    measured = standing()
    target = Rotation.from_euler("y", [[10], [-10]], degrees=True)
    orientation = target.as_quat(scalar_first=True)
    tool = [0.154, 0.0, 0.0]
    center = measured.positions[4:6] + tool
    positions = center - target.apply(tool)
    response = WristFeedback(gain=1.0, smoothing_s=0.0, point="pads")
    xyz, wxyz = WristCorrection().apply(response, measured, positions, orientation)
    corrected = Rotation.from_quat(wxyz, scalar_first=True)
    np.testing.assert_allclose(xyz + corrected.apply(tool), center)
    np.testing.assert_allclose(corrected.as_rotvec(), 2 * target.as_rotvec(), atol=1e-10)


def test_wrist_feedback_filters_the_two_hands_independently() -> None:
    measured = standing()
    delta = np.array([[0.03, 0.01, 0], [0, 0, -0.02]])
    positions = measured.positions[4:6] + delta
    orientation = measured.orientations[4:6]
    response = WristFeedback(gain=2.0, smoothing_s=0.02)
    correction = WristCorrection()
    first, _ = correction.apply(response, measured, positions, orientation)
    second, _ = correction.apply(response, measured, positions, orientation)
    np.testing.assert_allclose(first, positions + delta)
    np.testing.assert_allclose(second, positions + 1.5 * delta)


def test_level_preserves_the_pinch_under_imu_tilt_and_follows_a_turn() -> None:
    grasp = standing()
    pitch = Rotation.from_euler("y", 12, degrees=True)
    orientation = Rotation.from_euler("ZY", [[5, 37], [-8, 24]], degrees=True)
    xyz = grasp.positions[4:6]
    wrist = orientation.as_quat(scalar_first=True)
    servo = WristCorrection()
    servo.level(grasp, pitch, xyz, wrist)
    pelvis = Rotation.from_euler("ZYX", [135, -4, 10], degrees=True)
    shift, wxyz = servo.level(grasp, pelvis, xyz, wrist)
    turn = Rotation.from_quat(wxyz, scalar_first=True)
    expected = Rotation.from_euler("z", 135, degrees=True) * pitch
    np.testing.assert_allclose((pelvis * turn * expected.inv()).as_rotvec(), 0, atol=1e-12)
    tool = [0.154, 0, 0]
    np.testing.assert_allclose(shift + turn.apply(tool), xyz + orientation.apply(tool))


def test_pitch_trim_continuous_across_grasp_and_landing() -> None:
    trim = CarryAttitude(lift_pitch_deg=30, landing_pitch_deg=10, pivot_m=0.125)
    grasp = standing()
    xyz, quat = grasp.positions[4:6], grasp.orientations[4:6]
    tool = [trim.pivot_m, 0, 0]
    for phase, t, expected in (
        ("tote_lift", 0.0, 0),
        ("tote_lift", 0.5, 15),
        ("tote_lift", 1.0, 30),
        ("hold", 0.0, 30),
        ("carry", 0.3, 30),
        ("center", 0.0, 30),
        ("center", 0.5, 20),
        ("center", 1.0, 10),
        ("place", 0.0, 10),
        ("tote_release", 1.0, 10),
    ):
        shift, wxyz = trim.trim(phase, t, xyz, quat)
        turn = Rotation.from_quat(wxyz, scalar_first=True)
        np.testing.assert_allclose(turn.as_euler("xyz", degrees=True)[:, 1], expected)
        np.testing.assert_allclose(shift + turn.apply(tool), xyz + tool, atol=1e-12)


@pytest.mark.parametrize("side", [-1, 1])
def test_bottle_approach_uses_available_space_next_to_the_lip(side: int) -> None:
    inputs = PackingFeedback(SITE)
    gap = 0.058
    loose = (-0.42, side * (SITE.tote_m[0] / 2 + gap))
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (0.0, 0.0), loose))
    stock = inputs.stock(10.13, "ready")
    program = PackingProgram(
        POLICY, inputs, PackingApproach(True, stock.tote, stock, ()), standing()
    )
    dex = Dex1Calibration()
    for phase in ("over", "lower", "close", "release"):
        program.index = next(i for i, stage in enumerate(program.stages) if stage.name == phase)
        opening = program.openings[program.hand]
        assert program.openings[1 - program.hand] == 1
        if phase in ("over", "lower"):
            finger = dex.finger_position(dex.opening_position(opening))
            assert 0.0229 + finger > 0.076 / 2
            assert 0.03894 + finger < gap
        else:
            assert opening == (0 if phase == "close" else 1)


def test_learned_carry_reads_only_gravity_and_the_last_pitch() -> None:
    grasp = standing()
    rot = Rotation.from_euler("y", [[-8], [0], [0], [0], [55], [47]], degrees=True)
    orientation = rot.as_quat(scalar_first=True)
    after_turn = (Rotation.from_euler("z", 2.4) * rot).as_quat(scalar_first=True)
    obs = carry_observation(orientation)
    np.testing.assert_allclose(obs, carry_observation(after_turn), atol=1e-14)
    np.testing.assert_allclose(
        obs, [np.sin(np.deg2rad(8)), 0, np.cos(np.deg2rad(55)), np.cos(np.deg2rad(47))]
    )
    actor = CarryActor(weights=(0.8, 0, -0.5, 0.1, 0.2), bias=0.4, scale_rad=0.2)
    assert POLICY.carry_actor is None
    candidate = POLICY.model_copy(update={"carry_actor": actor})
    assert PackingCandidate.model_validate_json(candidate.model_dump_json()).carry_actor == actor
    policy = CarryPitch(actor)
    desired = 0.2 * np.tanh(np.dot(actor.weights[:4], obs) + 0.4)
    for i in range(ACTION_STRIDE):
        pitch = policy.step(orientation if i == 0 else grasp.orientations, 6)
        assert pitch == pytest.approx(desired * (1 - (1 - PITCH_RESPONSE) ** (i + 1)))
    updated = policy.step(orientation, 6)
    assert updated > pitch
    assert policy.target == pytest.approx(0.2 * np.tanh(np.dot(actor.weights, [*obs, pitch]) + 0.4))
    xyz = grasp.positions[4:6]
    shift, wxyz = pitch_about_grip(xyz, orientation[4:6], updated)
    delta = Rotation.from_quat(wxyz, scalar_first=True)
    tool = [0.154, 0, 0]
    np.testing.assert_allclose(shift + delta.apply(tool), xyz + rot[4:6].apply(tool))
    assert CarryPitch(actor).step(orientation, 6) == pytest.approx(desired * PITCH_RESPONSE)


def test_receiver_landing_uses_the_current_footprint_after_lowering() -> None:
    policy = POLICY.model_copy(update={"nearest_landing": True})
    feedback = PackingFeedback(SITE)
    owner = PackingActions(policy, "1" * 64, feedback)
    for stamp in (10, 10.12):
        feedback.count(stamp, observed(stamp, full=True))
    program = owner.prepare(DELIVER, 10.14, standing())
    assert isinstance(program, PackingProgram)

    def stroke(phase: str, now: float, center: tuple[float, float], gap: float) -> None:
        for t in (now - 0.12, now):
            feedback.gap(t, RimClearance(t, center, gap, 0.002))
        program.index = next(i for i, stage in enumerate(program.stages) if stage.name == phase)
        program._check_effect(now)

    stroke("carry", 11.0, (1.31, 0.28), 0.14)
    # Front edge plus half the width and the same clearance as a fixed goal.
    x = SITE.destination.x[0] + SITE.tote_m[1] / 2 + 0.03
    np.testing.assert_allclose(program.placement_goal, [x, 0.28])
    np.testing.assert_allclose(program.placement_shift[:2], [(1.31 - x) * policy.landing_gain, 0])
    # The tote moves more than 95 mm along the table while lowering.
    # Do not pull back toward a stale point when the new footprint fits.
    stroke("center", 12.0, (x + 0.01, 0.39), 0.055)
    np.testing.assert_allclose(program.placement_goal, [x + 0.01, 0.39])
    np.testing.assert_allclose(program.placement_shift[:2], -np.asarray(policy.landing_bias_m))
    stroke("place", 13.0, (x, 0.34), 0.01)
    with pytest.raises(ValueError, match="not close enough"):
        stroke("place", 14.0, (x - 0.031, 0.34), 0.01)
    with pytest.raises(ValueError, match="not close enough"):
        stroke("place", 15.0, (x, 0.34), 0.04)


def test_receiver_inset_moves_inward_and_preserves_the_far_edge_clearance() -> None:
    center = np.array([SITE.destination.x[0], 0.28])
    assert SITE.nearest_landing(center, 0.027)[0] == pytest.approx(
        SITE.nearest_landing(center)[0] + 0.027
    )
    center[0] = SITE.destination.x[1]
    np.testing.assert_array_equal(SITE.nearest_landing(center, 0.027), SITE.nearest_landing(center))


def test_delivery_inventory_must_match_the_selected_landing() -> None:
    feedback = PackingFeedback(SITE)
    for stamp in (10, 10.12):
        feedback.count(stamp, observed(stamp, full=True, end=True, displacement=0.11))
    with pytest.raises(ValueError, match="landing tolerance"):
        feedback.stock(10.14, "delivered")
    goal = np.array(SITE.goal_xy_m) + np.array([0.11, 0])
    stock = feedback.stock(10.14, "delivered", nearest_landing=True)
    np.testing.assert_allclose(stock.tote[:2], goal)


def test_rotated_delivery_can_fit_the_worktop() -> None:
    feedback = PackingFeedback(SITE)
    for stamp in (10, 10.12):
        view = observed(stamp, full=True, end=True)
        matrix = view.container.to_matrix()
        matrix[:3, :3] = Rotation.from_euler("z", np.pi / 2 + 0.18).as_matrix()
        container = Transform.from_matrix(matrix, frame_id="survey", child_frame_id="bin", ts=stamp)
        feedback.count(stamp, replace(view, container=container))
    stock = feedback.stock(10.13, "delivered", nearest_landing=True)
    assert stock.yaw_rad == pytest.approx(0.18)


@pytest.mark.parametrize("yaw", [0.0, -0.18, 0.21])
def test_lowering_opens_each_jaw_for_its_observed_error_at_the_lip(yaw: float) -> None:
    policy = POLICY.model_copy(update={"rim_opening": 0.23})
    feedback = PackingFeedback(SITE)
    owner = PackingActions(policy, "1" * 64, feedback)
    turn = Rotation.from_euler("z", yaw)
    for t in (10.0, 10.12):
        view = observed(t, full=True)
        matrix = view.container.to_matrix()
        matrix[:3, :3] = turn.as_matrix() @ matrix[:3, :3]
        container = Transform.from_matrix(matrix, frame_id="survey", child_frame_id="bin", ts=t)
        feedback.count(t, replace(view, container=container))
    program = owner.prepare(DELIVER, 10.14, standing())
    assert isinstance(program, PackingProgram)
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "tote_lower")
    assert program.stock is not None
    measured = SITE.frame.task(standing())
    for i, side in enumerate((-1, 1)):
        measured.positions[4 + i] = program.stock.tote + turn.apply(
            [0.0, side * (SITE.tote_m[0] / 2 - 0.017 / 2), SITE.tote_m[2] + 0.154]
        )
        measured.orientations[4 + i] = (turn * Rotation.from_euler("y", 90, degrees=True)).as_quat(
            scalar_first=True
        )
    program.correct(10.2, SITE.frame.odom(measured))
    assert program.openings == pytest.approx((0.23, 0.23))
    measured.positions[4] += turn.apply([0.0, 0.016, 0.0])
    program.correct(10.22, SITE.frame.odom(measured))
    left, right = program.openings
    assert left == pytest.approx(0.4546, abs=0.001)
    assert right == pytest.approx(0.23)
    # Odom is a half turn from the survey. Only the displaced wrist moves.
    expected = turn.apply([[0, 0.016, 0], [0, 0, 0]])
    np.testing.assert_allclose(program.rim_offset, expected, atol=1e-8)
    program.index += 1
    assert program.openings == (0.0, 0.0)


@pytest.mark.parametrize("side", [-1, 1])
def test_direct_reach_from_parked_wrists_retains_raise_for_low_hands(side: int) -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, replace(observed(t), loose=((-0.41, side * 0.25),)))
    actions = PackingActions(POLICY, "1" * 64, inputs)
    pose = _approaching(0, 0.045, 0)
    pose.positions[4:6, 1] = (0.293, -0.293)
    pose.positions[4:6, 0] = 0.202
    high = actions.prepare(LOAD, 10.13, pose)
    assert isinstance(high, PackingProgram)
    assert high.stages[0].name == "over"
    pose.positions[4, 2] = SITE.source.height
    low = actions.prepare(LOAD, 10.13, pose)
    assert isinstance(low, PackingProgram)
    assert low.stages[0].name == "raise"


@pytest.mark.parametrize("side", [-1, 1])
def test_deep_transfer_passes_the_near_shoulder_before_setting_down(side: int) -> None:
    policy = POLICY.model_copy(update={"wrist_descent_s": 2.5})
    stock = packing.Stock(
        tote=np.array([-0.455, 0.0, SITE.source.height]),
        bottle=np.array([-0.566, side * 0.22, SITE.source.height]),
        pocket=(0.0387, side * 0.084, 0.007),
        packed_count=4,
        loose_count=2,
    )
    stages = {s.name: s for s in packing._stages(SITE, policy, stock, standing())}
    poses = {name: SITE.frame.task(s.target).positions[stock.hand] for name, s in stages.items()}
    assert stages["lower"].duration == pytest.approx(2.5)
    assert poses["move"][0] > poses["set"][0]
    assert poses["move"][2] > poses["set"][2]
    np.testing.assert_allclose(poses["set"], poses["release"])
    np.testing.assert_allclose(poses["lower"], poses["close"])


def _learned_program() -> PackingCandidate:
    # Fixed displacements make a frame, sign or phase error immediately visible.
    return PackingCandidate.model_validate(
        {
            **POLICY.model_dump(),
            "wrist_descent_s": 2.5,
            "reach_actor": dict(
                approach=[[0, 0], [0, 0], [0.8, 0.1]],
                alignment=[[0, 0.006], [0, -0.008]],
                reach=[[0, 0, 0]] * 6 + [[0.003, 0.004, 0.005]],
                release=[[[0.002, 0.003], [0.004, 0.005]], [[0.006, 0.007], [0.008, 0.009]]],
            ),
        }
    )


def test_reach_scores_choose_between_feasible_stances() -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (0.0, 0.0), (-0.545, 0.24)))
    pose = standing()
    policy = _learned_program()
    assert PackingApproach.plan(inputs, 10.13, True, pose).stages
    fast = PackingApproach.plan(inputs, 10.13, True, pose, policy=policy)
    assert fast.stock is not None and not fast.stages
    for actual in (_approaching(0.3, 0.0, 0.0), _approaching(0.0, -0.18, 0.0)):
        assert PackingApproach.plan(inputs, 10.13, True, actual, policy=policy).stages


def test_extended_pinch_keeps_one_face_offset_and_near_servo_is_unchanged() -> None:
    policy = _learned_program()
    original = policy.model_copy(update={"reach_actor": None})

    def targets(x: float, actor: PackingCandidate) -> dict[str, FloatArray]:
        stock = packing.Stock(
            np.array([-0.455, 0.0, 0.75]),
            np.array([x, -0.24, 0.75]),
            pocket=(0.0387, 0.0, 0.007),
        )
        return {
            step.name: step.target.positions[0]
            for step in packing._stages(SITE, actor, stock, standing())
        }

    for x in (-0.49, -0.56):
        new = targets(x, policy)
        old = targets(x, original)
        for stage in ("lower", "close"):
            np.testing.assert_allclose(new[stage] - old[stage], [0.017, 0, 0], atol=1e-12)
        assert new["set"][2] - old["set"][2] == pytest.approx(0.019)
    near = targets(-0.40, policy)
    for stage, position in targets(-0.40, original).items():
        np.testing.assert_array_equal(near[stage], position)


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize(("error_rad", "angle"), [(0.21, 0.4), (-0.1, 0.193)])
def test_visual_transfer_limits_only_the_accumulated_wrist_rotation(
    side: int, error_rad: float, angle: float
) -> None:
    stock = packing.Stock(
        tote=np.array([-0.455, 0.0, SITE.source.height]),
        bottle=np.array([-0.566, side * 0.22, SITE.source.height]),
        pocket=(0.0387, side * 0.084, 0.007),
    )
    policy = _learned_program().model_copy(
        update={"visual_motion": packing.MotionSettings(sha256="b" * 64)}
    )
    program = PackingProgram(
        policy, PackingFeedback(SITE), PackingApproach(True, stock.tote, stock, ()), standing()
    )
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "move")
    goal = program.stages[program.index].target
    hand = stock.hand
    previous = goal.orientations.copy()
    nominal = Rotation.from_quat(previous[hand], scalar_first=True)
    previous[hand] = (Rotation.from_rotvec([0.27, 0, 0]) * nominal).as_quat(scalar_first=True)
    program._target = KeypointPoses(goal.positions.copy(), previous.copy())
    actual = Rotation.from_rotvec([-error_rad, 0, 0]) * nominal
    observed = KeypointPoses(goal.positions[:2].copy(), goal.orientations[:2].copy())
    observed.orientations[hand] = actual.as_quat(scalar_first=True)
    error = np.array([0.018, -0.015, 0.01])
    observed.positions[hand] += error
    update = program._refine(4.0, observed)
    expected = goal.positions.copy()
    expected[hand] -= 0.77 * error
    np.testing.assert_allclose(update.target.positions, expected, atol=1e-12)
    desired = goal.orientations.copy()
    desired[hand] = (Rotation.from_rotvec([angle, 0, 0]) * nominal).as_quat(scalar_first=True)
    np.testing.assert_allclose(update.target.orientations, desired, atol=1e-12)


@pytest.mark.parametrize("hand", [0, 1])
@pytest.mark.parametrize("overhang", [0.0, 0.009])
def test_pregrasp_is_mirrored_and_seating_leaves_xy_to_the_eye(hand: int, overhang: float) -> None:
    s = 2 * hand - 1
    stock = packing.Stock(
        np.array([-0.455, 0.0, 0.75]),
        np.array([-0.49, 0.24 * s, 0.75]),
        pocket=(0.0387, 0.084 * s, 0.007),
        paddle_xy_m=(-0.49, s * (0.24 + overhang)),
    )
    plan = PackingApproach(True, stock.tote, stock, ())
    policy = _learned_program()
    program = PackingProgram(policy, PackingFeedback(SITE), plan, standing())
    # Survey X and Y are reversed in odometry.
    assert policy.reach_actor is not None
    np.testing.assert_allclose(
        program._reach_offset(policy.reach_actor), [-0.003, -0.004 * s, 0.005]
    )
    np.testing.assert_allclose(program.approach_arc(0.0), np.zeros(3))
    np.testing.assert_allclose(
        program.approach_arc(0.425),
        [0.0, (0.008 if hand else -0.006) - s * overhang, 0.0],
        atol=1e-12,
    )
    np.testing.assert_allclose(program.approach_arc(1.0), np.zeros(3), atol=1e-12)
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "set")
    goal = program.stages[program.index].target
    old = packing._stages(SITE, POLICY, stock, standing())[program.index].target
    np.testing.assert_allclose(
        goal.positions[hand] - old.positions[hand], [-0.011, 0.003 * s, 0.016]
    )
    program._target = goal
    measured = KeypointPoses(goal.positions[:2].copy(), goal.orientations[:2].copy())
    measured.positions[hand] += [0.02, -0.015, 0.01]
    update = program._refine(4.0, measured)
    np.testing.assert_allclose(
        update.target.positions[hand] - goal.positions[hand], [0.0, 0.0, -0.0077], atol=1e-10
    )
    np.testing.assert_allclose(update.target.orientations, goal.orientations)


@pytest.mark.parametrize(("gap", "rise"), [(0.060, 0.08), (0.036, 0.08), (0.205, 0.0)])
def test_lift_uses_air_under_lowest_corner_and_available_stride(gap: float, rise: float) -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        inputs.count(t, observed(t, full=True))
        inputs.gap(t, RimClearance(t, (-0.455, 0.0), gap, 0.002, base_drop_m=0.034))
    pose = standing()
    approach = PackingApproach.plan(inputs, 1.13, False, None)
    program = PackingProgram(POLICY, inputs, approach, pose)
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "hold")
    program._check_effect(1.13)
    assert inputs.clearance(1.13, at_grip=True)[1] == pytest.approx(gap - 0.034)
    assert program._gait.arrival_rise_m == pytest.approx(rise)


def test_lift_does_not_drag_a_corner_that_is_still_on_the_desk() -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        inputs.count(t, observed(t, full=True))
        inputs.gap(t, RimClearance(t, (-0.455, 0.0), 0.034, 0.002, base_drop_m=0.034))
    approach = PackingApproach.plan(inputs, 1.13, False, None)
    program = PackingProgram(POLICY, inputs, approach, standing())
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "hold")
    with pytest.raises(ValueError, match="clear the source"):
        program._check_effect(1.13)


def _packed_depth(count: int) -> np.ndarray:
    # Registered 5 mm cells in the measured long/short axes of the floor.
    depth = np.zeros((54, 32), dtype=np.float32)
    for row, col in [(10, 8), (27, 8), (44, 8), (10, 24), (27, 24), (44, 24)][:count]:
        depth[row - 5 : row + 5, col - 5 : col + 5] = 0.11
    return depth


def test_last_release_with_hidden_pumps_remains_observable_for_tote_pickup() -> None:
    feedback = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t), contents=_packed_depth(5)))
    before = feedback.stock(1.13, "ready")
    for t in (3.0, 3.12):
        feedback.count(
            t, replace(observed(t, full=True), packed=PACKED[:3], contents=_packed_depth(6))
        )
    placed = feedback.stock(3.13, "loaded", before=before)
    assert placed.packed_count == 6 and placed.loose_count == 0
    assert feedback.source_loaded(3.14)
    assert not feedback.source_loaded(4.00)
    for t in (5.0, 5.12):
        feedback.count(
            t, replace(observed(t, full=True), packed=PACKED[:4], contents=_packed_depth(5))
        )
    assert not feedback.source_loaded(5.13)


@pytest.mark.parametrize(("old", "new"), [(5, 5), (6, 6), (4, 5)])
def test_missing_loose_bottle_alone_cannot_confirm_six(old: int, new: int) -> None:
    # Five leaning bottles can cover every pocket even before the pick.
    feedback = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t), contents=_packed_depth(old)))
    before = feedback.stock(1.13, "ready")
    for t in (3.0, 3.12):
        feedback.count(
            t, replace(observed(t, full=True), packed=PACKED, contents=_packed_depth(new))
        )
    with pytest.raises(packing.InventoryOccludedError):
        feedback.stock(3.13, "loaded", before=before)
    assert not feedback.source_loaded(3.14)


def test_coverage_cannot_choose_the_next_vacancy_when_pumps_are_hidden() -> None:
    feedback = PackingFeedback(SITE)
    loose = tuple((x, y) for x in (-0.40, -0.50, -0.60) for y in (0.25, -0.25))
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t), packed=(), loose=loose, contents=_packed_depth(0)))
    before = feedback.stock(1.13, "ready")
    for t in (3.0, 3.12):
        feedback.count(
            t, replace(observed(t), packed=(), loose=loose[1:], contents=_packed_depth(1))
        )
    with pytest.raises(packing.InventoryOccludedError):
        feedback.stock(3.13, "loaded", before=before)
    with pytest.raises(packing.InventoryOccludedError):
        feedback.stock(3.14, "ready")


def test_learned_observations_can_select_a_target_without_an_exact_manifest() -> None:
    feedback = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t), packed=PACKED[:2], learned=True))
    target = feedback.stock(1.13, "ready")
    np.testing.assert_allclose(target.bottle, [-0.4, -0.25, 0.75])
    assert (target.packed_count, target.loose_count) == (2, 1)
    for t in (2.0, 2.12):
        feedback.count(t, replace(observed(t), packed=PACKED[:2], loose=(), learned=True))
    seen = feedback.stock(2.13, "loaded", before=target)
    assert (seen.packed_count, seen.loose_count) == (2, 0)


def test_learned_inventory_does_not_invent_a_missing_target() -> None:
    feedback = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t), packed=(), loose=(), learned=True))
    assert not feedback.source_loaded(1.13)
    with pytest.raises(packing.InventoryOccludedError, match="No current pickup target"):
        feedback.stock(1.13, "ready")


def test_learned_reach_excludes_a_different_object_seen_during_occlusion() -> None:
    feedback = PackingFeedback(SITE)
    feedback.count(
        1.0,
        replace(
            observed(1.0), packed=(), loose=((-0.57, 0.24),), loose_widths=(0.066,), learned=True
        ),
    )
    feedback.count(1.12, replace(observed(1.12), packed=(), loose_widths=(0.066,), learned=True))
    target = feedback.stock(1.13, "ready")
    np.testing.assert_allclose(target.bottle, [-0.4, -0.25, 0.75])


def test_tote_offer_does_not_depend_on_the_loose_detection_count() -> None:
    inputs = PackingFeedback(SITE)
    owner = PackingActions(
        POLICY.model_copy(update={"perception_sha256": "a" * 64}), "1" * 64, inputs
    )
    action = Action(verb="pick", target=SITE.roles.item)
    for t in (10.0, 10.12):
        inputs.count(t, replace(observed(t), learned=True))
    menu = owner.context(10.13, None, standing())
    menu.resolve(action, menu.revision)
    assert menu.state == "ready"
    pickup = owner.prepare(action, 10.13, standing())
    assert isinstance(pickup, PackingProgram) and not pickup.loading
    blocked = owner.context(10.13, "Operator stopped motion", standing())
    with pytest.raises(ValueError, match="Operator stopped motion"):
        blocked.resolve(action, blocked.revision)


def test_scene_decision_uses_observations_independently_of_the_count() -> None:
    feedback = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        feedback.count(t, replace(observed(t, full=True), learned=True, completion_logit=-2.0))
    assert not feedback.source_loaded(1.13)
    for t, score in ((2.0, 3.0), (2.12, 2.0), (2.24, -1.0)):
        feedback.count(
            t,
            replace(observed(t), packed=PACKED[:3], loose=(), learned=True, completion_logit=score),
        )
    assert feedback.source_loaded(2.25)
    assert feedback.stock(2.25, "loaded").packed_count == 3


def test_previous_pick_protects_hidden_center_after_tote_moves() -> None:
    feedback = PackingFeedback(SITE)
    # A pump disappears behind its new neighbour after the fifth insertion.
    prior = [(-33, -72), (-4, -3), (0, 83), (46, -43)]
    visible = [(-45, -76), (-9, 86), (43, -45), (48, 24)]

    def expose(t: float, points: list[tuple[int, int]], yaw: float, shift: float) -> None:
        view = observed(t, displacement=shift)
        m = view.container.to_matrix()
        rotation = Rotation.from_euler("z", yaw).as_matrix()
        m[:3, :3] = rotation @ m[:3, :3]
        transform = Transform.from_matrix(m, frame_id="survey", child_frame_id="bin", ts=t)
        xy = np.asarray(points) @ rotation[:2, :2].T / 1000 + m[:2, 3]
        feedback.count(
            t,
            replace(
                view,
                container=transform,
                packed=tuple((x, y) for x, y in xy),
                learned=True,
                completion_logit=-1.0,
            ),
        )

    for t in (1.0, 1.12):
        expose(t, prior, 0.0, 0.0)
    before = feedback.stock(1.13, "ready")
    for t in (2.0, 2.12):
        expose(t, visible, 0.1, 0.015)
    seen = feedback.stock(2.13, "loaded", before=before)
    assert seen.view and not seen.view.load_complete
    assert seen.packed_count == 4
    next_pick = feedback.stock(2.13, "ready")
    assert next_pick.pocket == pytest.approx((0.0387, 0.084, 0.007))
    # Repeated queries do not reinforce the missing observation.
    assert feedback.stock(2.13, "ready").pocket == next_pick.pocket


@pytest.mark.parametrize("side", [-1, 1])
def test_near_pick_uses_measured_slot_and_withdraws_vertically(side: int) -> None:
    inputs = PackingFeedback(SITE)
    pose = standing()
    stock = packing.Stock(
        np.array([-0.455, 0.0, 0.75]),
        np.array([-0.40, side * 0.25, 0.75]),
        pocket=(-0.0387, side * 0.084, 0.007),
    )
    plan = PackingApproach(True, stock.tote, stock, ())
    policy = _learned_program()
    program = PackingProgram(policy, inputs, plan, pose)
    hand = stock.hand
    poses = {stage.name: stage.target.positions[hand] for stage in program.stages}
    assert poses["clear"][2] >= poses["move"][2]
    np.testing.assert_allclose(poses["clear"][:2], poses["release"][:2])
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "set")
    _hands(inputs, 10.0, closed=True)
    requests: list[PickupRequest] = []
    guidance = packing_control.PickupGuidance(requests.append)
    reference = SparseReference("three_point", pose.positions[None], pose.orientations[None])
    guidance.step(program, 10.0, pose, reference, 0.25)
    assert not program.wrist_led
    assert requests[0].pocket_xy_m == pytest.approx((0.4937, -side * 0.084))


def test_new_view_prefers_a_live_source_track_over_a_split_crown() -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        inputs.count(t, replace(observed(t), learned=True, packed=()))
    before = inputs.stock(1.13, "ready")
    for t in (2.0, 2.12):
        inputs.count(
            t, replace(observed(t), learned=True, loose=((-0.57, -0.23),), packed=PACKED[:1])
        )
    inputs.stock(2.13, "loaded", before=before)
    for t in (3.0, 3.12):
        inputs.count(
            t,
            replace(
                observed(t), learned=True, loose=((-0.568, -0.23), (-0.4, -0.1)), packed=PACKED[:1]
            ),
        )
    target = inputs.stock(3.13, "ready", after=2.5)
    np.testing.assert_allclose(target.bottle, [-0.568, -0.23, SITE.source.height])
    for t in (4.0, 4.12):
        inputs.count(t, replace(observed(t), learned=True, loose=(), packed=PACKED[:1]))
    with pytest.raises(packing.InventoryOccludedError):
        inputs.stock(4.13, "ready", after=3.5)


def test_open_row_keeps_the_short_transfer_for_the_active_wrist() -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        view = replace(
            observed(t),
            learned=True,
            packed=tuple((-0.49, y) for y in (-0.084, 0.0, 0.084)),
            loose=((-0.40, -0.25), (-0.57, 0.24), (-0.57, -0.24)),
        )
        inputs.count(t, view)
    stock = inputs.stock(1.13, "ready")
    assert stock.pocket == pytest.approx((0.0387, -0.084, 0.007))


def test_two_handed_tote_approach_recenters_after_one_armed_pick() -> None:
    inputs = PackingFeedback(SITE)
    for t in (1.0, 1.12):
        inputs.count(t, replace(observed(t, full=True), learned=True, completion_logit=1.0))
    plan = PackingApproach.plan(
        inputs, 1.13, False, _approaching(0.0, 0.0, 0.081), policy=_learned_program()
    )
    assert [s.name for s in plan.stages] == ["steady", "align"]
    assert plan.stages[-1].target.positions[2, 1] == pytest.approx(0.0)


@pytest.mark.parametrize(("hand", "y"), [(0, -0.25), (1, 0.25)])
def test_retry_tracks_sideways_barrel_and_holds_angle_over_tote(hand: int, y: float) -> None:
    feedback = PackingFeedback(SITE)
    for t, angle in ((12.0, 0.1), (12.12, np.pi + 0.1)):
        feedback.count(
            t,
            replace(
                observed(t),
                learned=True,
                loose=((-0.41, y),),
                side_grasps=(SideGrasp(angle, 0.031),),
            ),
        )
    stock = feedback.stock(12.13, "ready")
    assert stock.hand == hand
    assert stock.side_grasp is not None
    assert stock.side_grasp.yaw == pytest.approx(0.1)
    stages = {
        s.name: SITE.frame.task(s.target) for s in packing._stages(SITE, POLICY, stock, standing())
    }

    def pinch(phase: str) -> packing.FloatArray:
        target = stages[phase]
        turn = Rotation.from_quat(target.orientations[hand], scalar_first=True)
        return np.asarray(target.positions[hand] + turn.apply([packing.GRIP_PIVOT_M, 0, 0]))

    np.testing.assert_allclose(pinch("close"), [-0.41, y, SITE.source.height + 0.031], atol=1e-8)
    np.testing.assert_allclose(pinch("lift")[:2], pinch("close")[:2])
    np.testing.assert_allclose(pinch("release")[:2], stock.tote[:2], atol=1e-8)
    np.testing.assert_allclose(
        stages["close"].orientations[hand], stages["release"].orientations[hand]
    )
    assert pinch("close")[2] < pinch("over")[2] < pinch("lift")[2]
    assert pinch("lift")[2] > pinch("release")[2]
    assert pinch("release")[2] > stock.tote[2] + SITE.tote_m[2]
