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

"""Small independent stations and closed trial evidence. No hardware, models or real workspace."""

from dataclasses import replace
import json
import os
from pathlib import Path
from typing import Any
from unittest.mock import Mock

import numpy as np

import pytest

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.autoresearch.artifact import digest
from dimos.autoresearch.session import TrialRecord
from dimos.control.calibration.dynamics import DynamicsCalibration, JointValue
from dimos.control.tasks.g1_anchor_task.profile import MODEL_FILES
from dimos.evals.agents.g1_packing import _at_receiver, _Delivery, _restore_clock
from dimos.evals.environments.g1_packing import (
    MountError,
    PackingConfig,
    PackingEnvironment,
    _check_reference,
    _confirmed,
    _scale_pad_friction,
    _supports_confirmed,
)
from dimos.evals.environments.lib.g1_plant import DEX1_PADS, simulated_joint_model
from dimos.evals.environments.lib.packing_score import (
    PackingBodies,
    _DriveAudit,
    _FingerAudit,
    _pickup_forces,
    _withdrawal,
    finger_actuators,
)
from dimos.evals.suites import g1_anchor_packing, g1_packing
from dimos.evals.suites.g1_packing import (
    ApproachFailure,
    PackingDiagnostics,
    _incumbent,
    _next_probe,
    baseline,
    load_cases,
    revise,
)
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.mapping.relocalization.position_icp import PositionFix
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL, G1_JOINT_NAMES
from dimos.robot.unitree.g1.motion_reference import JOINT_NAMES
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingProgram, PackingSite
from dimos.robot.unitree.g1.packing_artifact import open_packing_candidate
from dimos.robot.unitree.g1.survey_tracking import SurveyReading
from dimos.robot.unitree.sim_assets import g1_usd


def test_both_policies_command_ranges_common_to_the_g1_and_simulated_body() -> None:
    motor = {j.name: j for j in G1_JOINT_MODEL.load().joints}
    usd = {j.name: j for j in g1_usd().joints}
    simulated = {j.name: j for j in simulated_joint_model().load().joints}
    for cmd, asset in zip(G1_JOINT_NAMES, JOINT_NAMES, strict=True):
        a, b, joint = motor[cmd], usd[asset], simulated[cmd]
        assert a.lower is not None and b.lower is not None
        assert a.upper is not None and b.upper is not None
        assert joint.lower == max(a.lower, b.lower)
        assert joint.upper == min(a.upper, b.upper)
        assert (joint.velocity, joint.effort) == (a.velocity, a.effort)


def example() -> PackingConfig:
    site = PackingSite(
        roles=TransferRoles(
            item="basket",
            item_name="Blue basket",
            source="near",
            source_name="Near",
            destination="far",
        ),
        source=WorkSurface("near", (-0.94, -0.30), (-0.58, 0.65), 0.75, ("+x",)),
        destination=WorkSurface("far", (1.23, 1.93), (-0.58, 0.65), 0.79, ("-x",)),
        mark_xy_m=(0, 0),
        goal_xy_m=(1.41, 0),
        tote_m=(0.29, 0.19, 0.105),
        scene_sha256="1" * 64,
        survey_sha256="2" * 64,
    )
    bodies = PackingBodies(
        tote="basket",
        bottom="base",
        loose="loose",
        packed=("a", "b", "c", "d", "e"),
        source="near",
        destination="far",
        floor="floor",
    )
    return PackingConfig(
        site=site,
        bodies=bodies,
        scene=Path("room.usda"),
        survey=Path("map.npy"),
        seed=172,
        tote_xy_m=(-0.455, 0),
        loose_xy_m=(-0.40, -0.25),
        packed_offsets_m=((-0.06, 0.06), (-0.03, 0), (0, 0.06), (0.03, 0), (0.06, 0.06)),
    )


def plan(**delta: Any) -> bytes:
    row = example().model_dump(mode="json")
    return json.dumps({"dev": [row], "heldout": [{**row, **delta}]}).encode()


def test_packing_cases_roundtrip_the_selected_dynamics_revision() -> None:
    profile = DynamicsCalibration(
        schema_version=1,
        unit="fixture",
        model_sha256="a" * 64,
        fit_sha256=("b" * 64,),
        values=(JointValue(joint="right_elbow_joint", property="damping", value=0.5),),
    )
    assert "calibration" not in example().model_dump()
    first = load_cases(
        plan(calibration={"main": profile.model_dump(mode="json")}, tote_mass_scale=0.93)
    )[1]
    assert isinstance(first.environment, PackingEnvironment)
    assert first.environment.config.calibration["main"].revision == profile.revision
    assert first.id != load_cases(plan(tote_mass_scale=0.93))[1].id


def test_case_id_pins_variation_but_not_storage_or_recorder() -> None:
    base, reserved = load_cases(plan(tote_mass_scale=0.93, output_root="not-an-output"))
    assert "dev" in base.tags and "heldout" in reserved.tags
    assert isinstance(reserved.environment, PackingEnvironment)
    assert reserved.environment.config.output_root == example().output_root
    assert reserved.id == load_cases(plan(tote_mass_scale=0.93, record_scans=True))[1].id
    assert reserved.id != load_cases(plan(tote_mass_scale=1.04))[1].id
    with pytest.raises(ValueError, match="Repeated physical"):
        load_cases(
            plan(
                seed=12,
                survey="relocated.npy",
                scene="another-folder/room.usda",
                record_scans=True,
                record_cameras=True,
            )
        )


@pytest.mark.parametrize(
    "changes",
    [
        {"interrupt": "stop"},
        {"heading": "registered"},
        {"profile": "as_imported"},
        {"require_drive_margin": True},
        {"register_heights": True},
        {"placement_tolerance_m": 0.010},
    ],
)
def test_disturbance_and_qualification_cannot_be_mixed(changes: dict[str, Any]) -> None:
    with pytest.raises(ValueError, match="one reviewed"):
        load_cases(plan(**changes))


def test_precision_is_an_additional_condition_on_the_same_physical_outcome() -> None:
    standard = example()
    precise = PackingConfig(
        **{**standard.model_dump(), "placement_tolerance_m": 0.010, "require_drive_margin": True}
    )
    for invalid in [0, -0.01, 0.0251, float("nan")]:
        with pytest.raises(ValueError, match="placement_tolerance_m"):
            PackingConfig(**{**standard.model_dump(), "placement_tolerance_m": invalid})
    record: dict[str, Any] = dict(issues=[], delivered=True, placement_error_m=0.0101)
    assert standard.qualification_issues(record) == []
    assert precise.qualification_issues(record) == [
        "Placement outside the requested tolerance",
        "Body drive margin not confirmed",
    ]
    assert record["issues"] == [] and record["delivered"]
    record.update(placement_error_m=0.010, body_drive={"passed": True})
    assert precise.qualification_issues(record) == []
    record.update(issues=["Lost pad contact"])
    assert precise.qualification_issues(record) == ["Lost pad contact"]


@pytest.mark.parametrize("hand", ["left", "right"])
def test_bottle_grade_requires_one_unassisted_pair_for_the_whole_pickup(hand: str) -> None:
    pads = np.array([[0, 0, 4, 5], [2, 3, 0, 0], [3, 4, 1, 0], [0, 0, 2, 3]], dtype=float)
    if hand == "right":
        pads = pads[:, [2, 3, 0, 1]]
    grip, assistance, credited = _pickup_forces(
        pads, np.array([0.0, 0, 0.4, 0]), np.array([False, True, True, True])
    )
    assert credited == hand
    np.testing.assert_allclose(grip, [0, 2, 3, 0])
    np.testing.assert_allclose(assistance, [9, 0, 1.4, 5])


def test_fingers_on_different_hands_cannot_earn_pickup_credit() -> None:
    grip, assistance, credited = _pickup_forces(
        np.array([[3.0, 0, 0, 2.0]]), np.zeros(1), np.array([True])
    )
    assert credited is None
    assert grip[0] == 0
    assert assistance[0] == 5


def test_start_rejects_colliding_bottles_and_an_off_table_reset() -> None:
    with pytest.raises(ValueError, match="five distinct"):
        load_cases(plan(packed_offsets_m=[(0, 0)] * 5))
    with pytest.raises(ValueError, match="worktop"):
        load_cases(plan(tote_xy_m=[-0.31, 0.0]))


def test_signal_cannot_be_retimed_by_replay() -> None:
    original = JointState(ts=10.04, name=["joint"], position=[1.0], velocity=[0.0], effort=[0.0])
    decoded = JointState.lcm_decode(original.lcm_encode())
    _restore_clock(original.ts, decoded)
    assert decoded.ts == original.ts
    with pytest.raises(ValueError, match="timestamp"):
        _restore_clock(original.ts + 0.001, decoded)


def test_survey_height_error_reaches_only_the_pilot() -> None:
    base = example()
    assert base.site == base.observed_site
    near = load_cases(plan(source_height_error_m=0.006))[1]
    far = load_cases(plan(destination_height_error_m=-0.007))[1]
    assert near.id != far.id
    for case, source, destination in ((near, 0.756, 0.79), (far, 0.75, 0.783)):
        assert isinstance(case.environment, PackingEnvironment)
        settings = case.environment.config
        estimate = settings.observed_site
        assert settings.site == base.site
        assert estimate.source.height == pytest.approx(source)
        assert estimate.destination.height == pytest.approx(destination)
        assert estimate.goal_xy_m == settings.site.goal_xy_m
        assert estimate.scene_sha256 == base.site.scene_sha256
    for invalid in (np.nan, np.inf, -0.035):
        with pytest.raises(ValueError):
            load_cases(plan(source_height_error_m=invalid))


def test_calibration_error_changes_only_the_assumed_sensor_frame() -> None:
    pose = np.eye(4)
    pose[0, 3] = 0.47
    estimated = MountError(translation_m=(0, 0.003, 0), rotation_vector_rad=(0, 0, 0.015)).apply(
        pose
    )
    np.testing.assert_array_equal(pose[:3, 3], [0.47, 0, 0])
    np.testing.assert_array_equal(estimated[:3, 3], [0.47, 0.003, 0])
    assert estimated[1, 0] == pytest.approx(np.sin(0.015))
    with pytest.raises(ValueError, match="calibration"):
        MountError(translation_m=(0.2, 0, 0))


@pytest.mark.parametrize("defect", ["repeat", "incomplete", "reorder", "unverified", "target"])
def test_physical_completion_still_requires_two_matching_receipts(defect: str) -> None:
    site = example().site
    steps = [{"verb": "load", "target": "basket"}, {"verb": "deliver", "target": "far"}]
    results = [
        dict(id=str(n), action=step.copy(), phase="done", state="succeeded")
        for n, step in enumerate(steps)
    ]
    status = dict(
        id="run",
        routine_id="test",
        step=2,
        total=2,
        steps=steps,
        action_id="1",
        state="succeeded",
        results=results,
    )
    assert _confirmed(status, site)
    if defect == "repeat":
        results[0]["id"] = results[1]["id"]
    elif defect == "incomplete":
        results.pop()
    elif defect == "reorder":
        results.reverse()
    elif defect == "unverified":
        results[0]["phase"] = "retract"
    else:
        results[1]["action"] = {"verb": "deliver", "target": "somewhere_else"}
    assert not _confirmed(status, site)


def test_revision_uses_contacts_then_robust_bias_and_never_reserve() -> None:
    reference = baseline()
    assistance = PackingDiagnostics(False, 1.3, 9.0, True, (0.003, -0.002))
    improved = revise(reference, [assistance], 2)
    assert improved and improved.pinch_along_m < reference.pinch_along_m
    assert improved.walk == reference.walk
    np.testing.assert_allclose(
        np.subtract(improved.landing_bias_m, reference.landing_bias_m), [0, 0.01]
    )
    clean = replace(assistance, base_up_n=0.05, passed=True)
    miss = replace(clean, passed=False, miss_m=(0.02, 0.01))
    adjusted = revise(improved, [clean, clean, miss], 3)
    assert adjusted and adjusted.pinch_along_m == improved.pinch_along_m
    np.testing.assert_allclose(
        np.subtract(improved.landing_bias_m, adjusted.landing_bias_m), clean.miss_m
    )
    assert revise(adjusted, [clean, clean], 4) is None
    with pytest.raises(ValueError, match="reserved"):
        PackingDiagnostics.read(TrialRecord(split="heldout", index=0, score=0.0))


def test_retain_already_solved_layouts_even_when_more_other_cases_pass() -> None:
    ok = PackingDiagnostics(True, 0.15, 5, True, (0.003, -0.002))
    bad = replace(ok, passed=False, base_up_n=1.3)
    previous = baseline()
    probe = revise(previous, [bad, bad, ok], 2)
    assert probe
    first = (previous, [bad, bad, ok])
    assert _incumbent([first, (probe, [ok, ok, bad])]) == first
    better = (probe, [ok, bad, ok])
    assert _incumbent([first, better]) == better
    with pytest.raises(ValueError):
        _incumbent([first, (probe, [ok, ok])])


def test_only_a_verified_failed_early_stop_can_have_no_carry_data(tmp_path: Path) -> None:
    metrics = tmp_path / "metrics.json"
    manifest = tmp_path / "manifest.json"
    metrics.write_text(
        json.dumps({"bottle_retained_to_insertion": True, "seated_s": 1.9, "tote_pickup_m": 0.0})
    )
    manifest.write_text(
        json.dumps({"config": example().model_dump(mode="json"), "candidate_sha256": "a" * 64})
    )
    trial = TrialRecord(
        split="dev",
        index=2,
        score=0.0,
        evidence={
            "artifact_sha256": "a" * 64,
            "artifacts": {
                "metrics": {"path": str(metrics), "sha256": digest(metrics)},
                "manifest": {"path": str(manifest), "sha256": digest(manifest)},
            },
        },
    )
    assert PackingDiagnostics.read(trial) is None
    with pytest.raises(ValueError, match="passing trial"):
        PackingDiagnostics.read(trial.model_copy(update={"score": 1.0}))
    metrics.write_text("{}")
    with pytest.raises(ValueError, match="Modified metrics"):
        PackingDiagnostics.read(trial)


def test_an_early_stop_does_not_block_repairs_on_measured_starts() -> None:
    initial = baseline()
    bad = PackingDiagnostics(False, 1.517, 8.8, True, (0.006, -0.003), 2900, 174)
    # The third layout stopped on post-insertion inventory before either hand
    # had grabbed the tote. Its zero pad load is uninformative.
    update = _next_probe([(initial, [bad, bad, None])])
    assert update and update.pinch_along_m == pytest.approx(-0.006)
    assert "2 of 3" in update.hypothesis and "8.800 N" in update.hypothesis
    assert _next_probe([(initial, [None, None, None])]) is None
    good = replace(bad, passed=True, base_up_n=0.2, outside_preview=0, limited_solves=0)
    assert _next_probe([(initial, [good, None, good])]) is None
    # After the prior grip succeeds twice, revise it using its own remaining
    # failure. Do not lose a solved layout or misalign starts in the process.
    more = _next_probe(
        [(initial, [bad, bad, None]), (update, [good, replace(bad, base_up_n=0.614), good])]
    )
    assert more and more.pinch_along_m == pytest.approx(-0.009)
    assert "0.614 N" in more.hypothesis
    assert _incumbent([(initial, [bad, good, None]), (update, [good, None, good])])[0] == initial
    assert _incumbent([(initial, [bad, good, bad]), (update, [bad, good, None])])[0] == initial


def test_a_failed_start_cannot_be_hidden_by_an_incomplete_history() -> None:
    bad = PackingDiagnostics(False, 1.517, 8.8, True, (0.006, -0.003))
    with pytest.raises(ValueError, match="differ"):
        _next_probe([(baseline(), [bad, None]), (baseline(), [bad])])


def test_delayed_registration_and_jaws_preserve_capture_clock() -> None:
    lens = CameraIntrinsics(width=64, height=48, fx=50, fy=50, cx=32, cy=24)
    mount = Registration(
        frame_id="torso_link",
        optical_frame="head",
        origin_m=(0, 0, 0),
        rotation_xyzw=(0, 0, 0, 1),
        depth_bias_m=0,
    )
    feedback = PackingFeedback(example().site)
    transport = _Delivery(feedback, lens, mount, 3, 1, 1)
    fix = PositionFix(np.zeros(3), 1.0, 0.0001)
    first = SurveyReading(Odometry(ts=10.0), fix, Pose())
    second = SurveyReading(Odometry(ts=10.04), fix, Pose())
    assert transport.odom(0, first) is first.root
    assert transport.odom(2, second) is None
    rgb = Image(data=np.zeros((48, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=10.04)
    depth = Image(data=np.zeros((48, 64), dtype=np.float32), format=ImageFormat.DEPTH, ts=10.04)

    def shaft(side: str) -> JointState:
        return JointState(
            ts=10.04, name=[f"{side}_dex1/motor"], position=[1.0], velocity=[0.0], effort=[-0.18]
        )

    assert (
        transport.publish(2, 10.04, (shaft("left"), shaft("right")), ("hold", second, rgb, depth))
        is None
    )
    with pytest.raises(ValueError, match="expired"):
        feedback.held(10.04, bottle=False)
    assert transport.publish(3, 10.06, None, None) is None
    assert feedback.held(10.06, bottle=False)
    assert transport.odom(4, None) is None
    assert transport.publish(4, 10.08, None, None) is None
    assert transport.odom(5, None) is second.root
    observed = transport.publish(5, 10.10, None, None)
    assert observed and observed["captured"] == 10.04 and observed["received"] == 10.10
    assert "error" in observed  # blank depth
    with pytest.raises(ValueError, match="expired"):
        feedback.held(10.13, bottle=False)


@pytest.mark.parametrize(
    "defect",
    [
        "phase",
        "mode",
        "age",
        "orientation",
        "offsets",
        "feedback",
        "sonic_wire17",
        "planner_command",
    ],
)
def test_verify_the_reference_used_by_the_tracker(defect: str) -> None:
    trace: dict[str, Any] = dict(
        phase="carry",
        mode="five_point",
        root_ts=12.0,
        sonic_wire17=np.zeros(17),
        planner_command=np.zeros(3),
        offsets=(0, 2),
        target_m=np.zeros((2, 6, 3)),
        target_wxyz=np.tile([1.0, 0.0, 0.0, 0.0], (2, 6, 1)),
        measured_m=np.zeros((6, 3)),
        measured_wxyz=np.tile([1.0, 0.0, 0.0, 0.0], (6, 1)),
    )
    _check_reference(trace, "carry", 12.02)
    if defect in ("sonic_wire17", "planner_command"):
        trace[defect][0] = np.nan
    if defect == "phase":
        trace["phase"] = "hold"
    if defect == "mode":
        trace["mode"] = "three_point"
    if defect == "age":
        trace["root_ts"] = 11.8
    if defect == "orientation":
        trace["target_wxyz"][1, 5, 0] = 0
    if defect == "offsets":
        trace["offsets"] = (0, 0)
    if defect == "feedback":
        trace["measured_m"][5, 0] = np.nan
    with pytest.raises(ValueError):
        _check_reference(trace, "carry", 12.02)


def test_cancelled_walk_can_only_replay_as_a_failed_attempt() -> None:
    trace: dict[str, Any] = dict(
        phase="cancelled",
        cancelled_from="carry",
        mode="three_point",
        root_ts=12.0,
        sonic_wire17=np.zeros(17),
        planner_command=np.zeros(3),
        offsets=(0, 3),
        target_m=np.zeros((2, 6, 3)),
        target_wxyz=np.tile([1.0, 0.0, 0.0, 0.0], (2, 6, 1)),
        measured_m=np.zeros((6, 3)),
        measured_wxyz=np.tile([1.0, 0.0, 0.0, 0.0], (6, 1)),
    )
    _check_reference(trace, "cancelled", 12.02, failed=True)
    with pytest.raises(ValueError, match="failed episode"):
        _check_reference(trace, "cancelled", 12.02)
    with pytest.raises(ValueError, match="Unexpected cancellation"):
        _check_reference({**trace, "phase": "carry"}, "carry", 12.02, failed=True)
    del trace["cancelled_from"]
    with pytest.raises(ValueError, match="previous phase"):
        _check_reference(trace, "cancelled", 12.02, failed=True)
    with pytest.raises(ValueError, match="tracking mode"):
        _check_reference({**trace, "phase": "carry"}, "carry", 12.02, failed=True)


def _material_scene(pair: bool = False) -> Any:
    # Contact between one free pad and one load. Everything else stays apart.
    names = (*DEX1_PADS, *example().bodies.loads)
    parts = []
    for i, name in enumerate(names):
        x = 0.19 if i == 4 else float(i)
        joint = "<freejoint/>" if i == 0 else ""
        parts.append(
            f'<body name="{name}" pos="{x} 0 0">{joint}<geom name="g{i}" size=".1"/></body>'
        )
    pairs = '<contact><pair geom1="g0" geom2="g4"/></contact>' if pair else ""
    return mujoco.MjModel.from_xml_string(
        f"<mujoco><worldbody>{''.join(parts)}</worldbody>{pairs}</mujoco>"
    )


@pytest.mark.parametrize("scale", [0.65, 0.98, 1.0, 1.05, 1.3])
def test_solved_pad_material_matches_the_trial(scale: float) -> None:
    model = _material_scene()
    priorities = model.geom_priority.copy()
    reference = model.geom_solref.copy()
    original = model.geom_friction.copy()
    _scale_pad_friction(model, example().bodies, scale)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data)
    assert data.ncon == 1
    assert data.contact[0].efc_address >= 0
    np.testing.assert_allclose(data.contact[0].friction[:2], scale)
    np.testing.assert_array_equal(model.geom_solref, reference)
    np.testing.assert_array_equal(model.geom_friction[4:], original[4:])
    np.testing.assert_array_equal(model.geom_friction[:, 1:], original[:, 1:])
    if scale == 1:
        np.testing.assert_array_equal(model.geom_priority, priorities)


def test_friction_trials_do_not_replace_custom_pair_or_compliance() -> None:
    with pytest.raises(ValueError, match="explicit pad"):
        _scale_pad_friction(_material_scene(pair=True), example().bodies, 0.8)
    model = _material_scene()
    model.geom_solref[4, 0] *= 2
    with pytest.raises(ValueError, match="contact profile"):
        _scale_pad_friction(model, example().bodies, 0.8)


def _body_plant() -> Any:
    bodies = "".join(
        f'<body><joint name="main/{name}" actuatorfrcrange="-10 10"/>'
        '<geom type="sphere" size="0.05" contype="0" conaffinity="0"/></body>'
        for name in JOINT_NAMES
    )
    # Deliberately reverse the actuator order, as e.g. scene composition could.
    motors = "".join(
        f'<motor name="main/{name}" joint="main/{name}"/>' for name in reversed(JOINT_NAMES)
    )
    return mujoco.MjModel.from_xml_string(
        f"<mujoco><worldbody>{bodies}</worldbody><actuator>{motors}</actuator></mujoco>"
    )


def test_demand_beyond_a_joint_limit_cannot_hide_behind_applied_torque() -> None:
    model = _body_plant()
    data = mujoco.MjData(model)
    check = _DriveAudit(model)
    data.ctrl[-1] = 12.0
    mujoco.mj_step(model, data)
    assert data.qfrc_actuator[0] == 10.0
    check.observe(1.998, data)
    assert check.report()["active_solves"] == 0
    check.observe(2.0, data)
    report = check.report()
    assert report["limited_solves"] == 1
    assert report["peak_demand_fraction"] == pytest.approx(1.2)
    assert report["peak_joint"] == JOINT_NAMES[0]
    assert not report["passed"]
    data.qfrc_actuator[0] = 9.0
    with pytest.raises(ValueError, match="not explained"):
        check.observe(2.002, data)
    model.actuator_forcelimited[0] = 1
    with pytest.raises(ValueError, match="direct actuators"):
        _DriveAudit(model)


@pytest.mark.parametrize(
    ("offset", "extra", "accepted"),
    [(0.45, 0.0, True), (0.451, 0.01, True), (0.6, 2.5, True), (0.1, 2.51, False)],
)
def test_preview_checks_the_full_motor_law_at_issue(
    offset: float, extra: float, accepted: bool
) -> None:
    model = _body_plant()
    check = _DriveAudit(model)
    repeat = len(G1_JOINT_NAMES)
    state = JointState(
        ts=10.0, name=list(G1_JOINT_NAMES), position=[0.0] * repeat, velocity=[-1.0] * repeat
    )
    command = MotorCommandArray(
        q=[offset] * repeat,
        dq=[1.0] * repeat,
        kp=[0.0] * repeat,
        kd=[2.5] * repeat,
        tau=[2.5 + extra] * repeat,
        timestamp=10.0,
    )
    check.preview(state, command)
    check.observe(2.0, mujoco.MjData(model))
    report = check.report()
    assert report["passed"] == accepted
    assert report["preview_violations"] == int(not accepted)
    assert report["peak_preview_fraction"] == pytest.approx((7.5 + extra) / 10.0)
    assert report["peak_tracking_rad"] == pytest.approx(offset)
    command.timestamp += 0.02
    with pytest.raises(ValueError, match="matching"):
        check.preview(state, command)
    command.timestamp = state.ts
    state.velocity[2] = float("nan")
    with pytest.raises(ValueError, match="Invalid"):
        check.preview(state, command)


def test_only_drive_evidence_proposes_a_different_support_controller() -> None:
    initial = baseline()
    grip = PackingDiagnostics(False, 1.3, 9.0, True, (0.0, 0.0), 2700, 210)
    revised = revise(initial, [grip], 2)
    assert revised is not None and revised.support == "tracker"
    clean = replace(grip, base_up_n=0.06)
    change = revise(revised, [clean], 3)
    assert change is not None and change.support == "gravity"
    assert change.walk.carry_inset_m > revised.walk.carry_inset_m
    assert change.walk.steps > revised.walk.steps
    assert change.variant == revised.variant
    assert "2700" in change.hypothesis and "210" in change.hypothesis
    assert revise(revised, [replace(clean, outside_preview=0, limited_solves=0)], 3) is None
    assert revise(change, [clean], 4) is None


def test_derating_one_hand_changes_its_actual_slide_effort_only() -> None:
    labels = [f"main/{s}_hand/finger_{i}_joint" for s in ("right", "left") for i in (2, 1)]
    bodies = "".join(
        f'<body><joint name="{label}" type="slide"/><geom type="sphere" size="0.05" contype="0" conaffinity="0"/></body>'
        for label in labels
    )
    motors = "".join(
        f'<position kp="1000" joint="{label}" forcerange="-20 20"/>' for label in labels
    )
    model = mujoco.MjModel.from_xml_string(
        f"<mujoco><worldbody>{bodies}</worldbody><actuator>{motors}</actuator></mujoco>"
    )
    model.actuator_forcerange[finger_actuators(model, "right")] *= 0.6
    model.actuator_gainprm[:, 0] = 100.0
    model.actuator_biasprm[:, 1] = -100.0
    audit = _FingerAudit(model)
    data = mujoco.MjData(model)
    # First command sets gains after observation starts.
    model.actuator_gainprm[:, 0] = 1000.0
    model.actuator_biasprm[:, 1] = -1000.0
    data.ctrl[:] = [-0.021, 0.011, 0.017, -0.023]
    mujoco.mj_step(model, data)
    audit.observe(data)
    report = audit.report()
    assert report["left_1"] == dict(limit_n=20, peak_n=20, limited_solves=1)
    assert report["left_2"]["peak_n"] == pytest.approx(17.0)
    assert report["right_1"]["peak_n"] == pytest.approx(11.0)
    assert report["right_1"]["limited_solves"] == 0
    assert report["right_2"] == dict(limit_n=12, peak_n=12, limited_solves=1)
    data.actuator_force[0] = 0
    with pytest.raises(ValueError, match="Unexpected Dex1"):
        audit.observe(data)
    model.actuator_forcelimited[0] = False
    with pytest.raises(ValueError, match="symmetric"):
        _FingerAudit(model)
    for factor in [0, -1, 1.01, float("nan")]:
        with pytest.raises(ValueError):
            load_cases(plan(left_finger_force_scale=factor))


def test_scan_registration_uses_emitter_fix_and_sensor_axes_once() -> None:
    reading = SurveyReading(
        Odometry(ts=1.0),
        PositionFix(np.array([1.0, 2.0, 3.0]), 1.0, 0.001),
        Pose(position=(0.8, 1.9, 2.7), orientation=(0.0, 0.0, 1.0, 0.0)),
    )
    mount = np.array(
        [[0.0, -1.0, 0.0, 0.12], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.04], [0.0, 0.0, 0.0, 1.0]]
    )
    points = reading.registered_points(np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 1.0]]), mount)
    assert np.allclose(points, [[1.0, 1.0, 3.0], [2.0, 2.0, 4.0]])
    with pytest.raises(ValueError):
        reading.registered_points(points, np.eye(3))


def test_height_check_compares_both_windows_to_physical_site() -> None:
    config = example().model_copy(update={"register_heights": True, "source_height_error_m": 0.012})
    x, y = config.site.source.height, config.site.destination.height

    def passed(rows: list[list[float]]) -> bool:
        return _supports_confirmed(
            {"worktops": {"confirmed": True, "measurements_m": rows}}, config
        )

    assert passed([[x, y], [x, y + 0.002]])
    assert not passed([[x, y], [x, y + 0.004]])
    assert not passed([[x + 0.012, y], [x + 0.012, y]])
    assert not passed([[x, y]])
    assert not passed([[x, np.nan], [x, y]])
    assert not _supports_confirmed({}, config)


def test_approach_search_uses_both_sides_of_the_retained_incumbent() -> None:
    start = baseline()
    rows = (ApproachFailure("retract"), ApproachFailure("close"))
    change = _next_probe([(start, rows)])
    assert change and change.bottle_offset_m < start.bottle_offset_m
    assert change.walk == start.walk and change.insertion_bias_m == start.insertion_bias_m
    reverse = _next_probe([(start, rows), (change, rows)])
    assert reverse and reverse.bottle_offset_m > start.bottle_offset_m
    insert = _next_probe([(start, rows), (change, rows), (reverse, rows)])
    assert insert and insert.bottle_offset_m == start.bottle_offset_m
    assert insert.insertion_bias_m != start.insertion_bias_m


def test_a_missed_start_does_not_count_as_a_zero_contact_carry() -> None:
    initial = baseline()
    failed = ApproachFailure("close")
    next_grip = _next_probe([(initial, [failed])])
    assert next_grip
    carry = PackingDiagnostics(False, 0.2, 2.0, False, (0.18, 0.01))
    assert _incumbent([(initial, [failed]), (next_grip, [carry])])[0] == next_grip
    assert _incumbent([(initial, [carry]), (next_grip, [failed])])[0] == initial


def test_rejected_carry_probes_do_not_end_the_paired_search() -> None:
    start = baseline()
    misses = [
        PackingDiagnostics(False, 0.2, 4.0, False, (0.18, 0.01)),
        PackingDiagnostics(False, 0.2, 4.0, False, (-0.05, 0.01)),
    ]
    first = _next_probe([(start, misses)])
    assert first and first.drive_gain < start.drive_gain
    second = _next_probe([(start, misses), (first, misses)])
    assert second and second.drive_gain > start.drive_gain
    better = [replace(row, miss_m=(0.04, 0.01)) for row in misses]
    assert _incumbent([(start, misses), (first, better)])[0] == first


def test_stance_slip_and_step_coverage_inform_the_next_probe() -> None:
    start = baseline()
    slipping = PackingDiagnostics(
        False, 0.2, 4, True, (0, 0), slip_m_s=0.04, clear_steps=2, missed_steps=1
    )
    first = _next_probe([(start, [slipping])])
    assert first and first.drive_smoothing_s != start.drive_smoothing_s
    clear = replace(slipping, slip_m_s=0.021)
    assert _incumbent([(start, [slipping]), (first, [clear])])[0] == first
    complete = replace(clear, missed_steps=0)
    assert _incumbent([(start, [clear]), (first, [complete])])[0] == first
    assert _next_probe([(first, [replace(complete, passed=True)])]) is None


def test_plan_varies_mark_but_keeps_benches_and_landing_fixed() -> None:
    station = example().site.model_dump(mode="json")
    left = {**station, "mark_xy_m": [0.11, 0.08]}
    right = {**station, "mark_xy_m": [0.11, -0.08]}
    assert load_cases(plan(site=left))[1].id != load_cases(plan(site=right))[1].id
    with pytest.raises(ValueError, match="one reviewed station"):
        load_cases(plan(site={**right, "goal_xy_m": [1.50, 0.0]}))


def test_keep_the_weakest_approach_when_no_start_has_finished() -> None:
    early = [ApproachFailure("align"), ApproachFailure("tote_lift")]
    first = baseline()
    second = _next_probe([(first, early)])
    assert second and second.approach_integral_gain > first.approach_integral_gain
    later = [ApproachFailure("tote_align"), ApproachFailure("close")]
    assert _incumbent([(first, early), (second, later)])[0] == second
    assert _incumbent([(second, later), (first, early)])[0] == second
    assert _incumbent([(first, early), (second, [None, later[0]])])[0] == first
    grasp = _next_probe([(first, [later[0]])])
    assert grasp and grasp.drive_brake_s > first.drive_brake_s


def test_stable_off_target_landings_inform_a_paired_proposal_without_passing() -> None:
    start = baseline()
    left = PackingDiagnostics(False, 0, 9.0, False, (0.011, 0.074), stable_release=True)
    right = replace(left, miss_m=(0.047, 0.012))
    incomplete = replace(left, miss_m=(0.004, 0.003), stable_release=False)
    assert revise(start, [left, incomplete], 2) is None
    changed = revise(start, [left, right], 2)
    assert changed
    np.testing.assert_allclose(
        np.subtract(changed.landing_bias_m, start.landing_bias_m), [-0.01, -0.01]
    )
    assert _incumbent([(start, [left, right]), (changed, [left, incomplete])])[0] == start
    assert not left.passed and not left.placed


def test_loaded_anticipation_probe_leaves_approach_unchanged() -> None:
    start = baseline().model_copy(update={"drive_feedforward": 0.32})
    carry = PackingDiagnostics(False, 0.0, 4.0, False, (0.11, 0))
    updated = _next_probe([(start, [carry])])
    assert updated and updated.drive_feedforward < start.drive_feedforward
    assert updated.drive_gain == start.drive_gain
    assert updated.drive_brake_s == start.drive_brake_s
    assert updated.approach_integral_gain == start.approach_integral_gain


@pytest.mark.parametrize(
    ("phase", "requested", "station"),
    [
        ("align", True, False),
        ("hold", True, False),
        ("carry", False, False),
        ("carry", True, True),
        ("center", False, True),
        ("place", True, True),
        ("rest", True, True),
    ],
)
def test_receiving_registration_starts_at_the_arrival_view(
    phase: str, requested: bool, station: bool
) -> None:
    assert not _at_receiver(None)
    program = Mock(spec=PackingProgram, phase=phase, needs_camera=requested)
    assert _at_receiver(program) is station


def test_both_packing_recipes_share_cases_and_grade() -> None:
    assert g1_anchor_packing.load_cases is g1_packing.load_cases
    assert g1_anchor_packing.PRACTICE.agent == g1_packing.PRACTICE.agent
    assert not g1_packing.PRACTICE.overrides
    assert "sonic_v1_1" not in load_cases(plan(tote_mass_scale=0.93))[0].tags


@pytest.mark.skipif("DIMOS_ANCHOR_RUNTIME" not in os.environ, reason="Needs Archon CPU release")
def test_anchor_practice_binds_release_to_candidate_and_evaluator(tmp_path: Path) -> None:
    runtime = Path(os.environ["DIMOS_ANCHOR_RUNTIME"]).resolve()
    recipe = g1_anchor_packing.PRACTICE
    assert recipe.overrides == (f"anchor_runtime={runtime}",)
    lock = tmp_path / "test.lock"
    lock.write_text("test dependencies")
    proposed = recipe.propose((), "test-anchor", lock)
    assert proposed
    bundle = tmp_path / "anchor.zip"
    bundle.write_bytes(proposed.bundle)
    with open_packing_candidate(bundle, anchor_runtime=runtime) as (program, installed):
        assert installed == runtime
        assert program.variant == "anchor_1_release_v0"
        assert program.walk == baseline().walk
    with pytest.raises(ValueError, match="contract"):
        with open_packing_candidate(bundle):
            pytest.fail("A SONIC run must not accept an Anchor artifact")


@pytest.mark.skipif("DIMOS_ANCHOR_RUNTIME" not in os.environ, reason="Needs Archon CPU release")
@pytest.mark.parametrize("filename", ["locomotion.json", "targets.npy"])
def test_anchor_artifact_includes_motionbricks_sidecars(tmp_path: Path, filename: str) -> None:
    runtime = Path(os.environ["DIMOS_ANCHOR_RUNTIME"])
    lock = tmp_path / "test.lock"
    lock.write_text("test dependencies")
    proposed = g1_anchor_packing.PRACTICE.propose((), "test-anchor", lock)
    assert proposed
    bundle = tmp_path / "candidate.zip"
    bundle.write_bytes(proposed.bundle)
    other = tmp_path / "other"
    for name in (*MODEL_FILES, "anchor-planner", "anchor-offline-policy"):
        asset = other / name
        asset.parent.mkdir(exist_ok=True, parents=True)
        if name.endswith(filename):
            asset.write_bytes(b"Different planner configuration")
        else:
            asset.symlink_to(runtime / name)
    with pytest.raises(ValueError, match=filename):
        with open_packing_candidate(bundle, anchor_runtime=other):
            pytest.fail("Changed planner inputs must change the evaluated candidate")


def test_withdrawal_reports_lost_support_after_an_accurate_landing() -> None:
    xy = np.array([[0.11, 0], [0.006, -0.006], [0.03, 0.01], [0.058, 0.017], [0.04, 0.01]])
    target = np.array([False, True, False, True, True])
    assert _withdrawal(["place"] * len(xy), xy, np.zeros(2), target, 0.002) is None
    movement = _withdrawal(
        ["place", "withdraw", "withdraw", "withdraw", "rest"], xy, np.zeros(2), target, 0.002
    )
    assert movement is not None
    assert movement["supported_at_start"]
    assert movement["start_error_m"] < 0.025 < movement["end_error_m"]
    assert movement["unsupported_s"] == pytest.approx(0.002)
    np.testing.assert_allclose(movement["displacement_m"], [0.052, 0.023])


def test_a_miss_during_withdrawal_preserves_the_loaded_route_and_grasp() -> None:
    parent = baseline()
    row = PackingDiagnostics(
        False, 0.1, 4.0, False, (0.058, 0.017), stable_release=True, shifted_on_withdrawal=True
    )
    first = _next_probe([(parent, [row])])
    assert first is not None
    second = _next_probe([(parent, [row]), (first, [row])])
    assert second is not None
    assert first.release_opening > parent.release_opening > second.release_opening
    for proposal in (first, second):
        ignore = {"release_opening", "name", "hypothesis"}
        assert proposal.model_dump(exclude=ignore) == parent.model_dump(exclude=ignore)
