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

"""Fast unit tests for the G1 skills harness, physical graders, and Pick teacher."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.robot.unitree.g1.skill_control import SkillGoal, SkillProprioception
from examples.g1_skills.benchmarks import grade_carry, grade_pick, grade_place
from examples.g1_skills.carry_teacher import PrivilegedCarryTeacher
from examples.g1_skills.harness import (
    BodyPoseSnapshot,
    ContactSummary,
    EpisodeResult,
    NominalPhysicsSnapshot,
    PrivilegedSnapshot,
    TickRecord,
)
from examples.g1_skills.pick_teacher import PrivilegedPickTeacher
from examples.g1_skills.place_teacher import PrivilegedPlaceTeacher

_TARGET = "/world/Handling/Amber02"
_OTHER = "/world/Handling/Amber01"
_TOTE = "/world/Handling/Tote"


def _pose(
    pos_world: tuple[float, float, float],
    pos_pelvis: tuple[float, float, float] | None = None,
    tilt_deg: float = 0.0,
) -> BodyPoseSnapshot:
    rad = np.deg2rad(tilt_deg)
    quat = np.array([np.cos(rad / 2.0), np.sin(rad / 2.0), 0.0, 0.0], dtype=np.float64)
    pw = np.asarray(pos_world, dtype=np.float64)
    pp = np.asarray(pos_pelvis if pos_pelvis is not None else (0.38, 0.25, -0.068), dtype=np.float64)
    return BodyPoseSnapshot(
        pos_world=pw,
        quat_wxyz_world=quat,
        pos_pelvis=pp,
        quat_wxyz_pelvis=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
        lin_vel_world=np.zeros(3, dtype=np.float64),
        tilt_deg=tilt_deg,
    )


def _proprio(
    ts: float,
    left_grip: tuple[float, float, float],
    right_grip: tuple[float, float, float] = (0.18, -0.25, -0.10),
    openings: tuple[float, float] = (1.0, 1.0),
) -> SkillProprioception:
    grips = np.array([left_grip, right_grip], dtype=np.float64)
    wrists = grips - np.array([[0.154, 0.0, 0.0], [0.154, 0.0, 0.0]], dtype=np.float64)
    quats = np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]], dtype=np.float64)
    return SkillProprioception(
        ts=ts,
        encoder_q=np.zeros(29, dtype=np.float64),
        wrists=wrists,
        wrist_quat=quats,
        grips=grips,
        openings=openings,
        finger_shaft_rad=(0.5, 0.5),
        finger_effort=(0.0, 0.0),
        torso_pitch=0.0,
    )


def _dummy_config() -> SimpleNamespace:
    return SimpleNamespace(
        site=SimpleNamespace(
            source=SimpleNamespace(height=0.725),
            destination=SimpleNamespace(height=0.777),
            tote_m=(0.2978, 0.1974, 0.1185),
            goal_xy_m=(1.253, 0.52),
        ),
        bodies=SimpleNamespace(loose=_TARGET, packed=(_OTHER,), tote=_TOTE),
        seed=42,
        pose_delay_ticks=0,
        jaw_delay_ticks=0,
        image_delay_ticks=0,
        delay_steps=0,
    )


def _synthetic_pick_episode(
    *,
    lift_m: float = 0.20,
    left_pads: tuple[float, float] = (10.0, 10.0),
    right_pads: tuple[float, float] = (0.0, 0.0),
    source_force: float = 0.0,
    other_robot_force: float = 0.0,
    other_tilt_deg: float = 0.0,
    pelvis_z: float = 0.79,
    n_ticks: int = 35,
    fault: str | None = None,
) -> EpisodeResult:
    source_z = 0.725
    records: list[TickRecord] = []
    for i in range(n_ticks):
        contacts = ContactSummary(
            bottle_pad_forces={_TARGET: (left_pads, right_pads), _OTHER: ((0.0, 0.0), (0.0, 0.0))},
            bottle_source_force={_TARGET: source_force, _OTHER: 0.8},
            bottle_tote_floor_force={_TARGET: 0.0, _OTHER: 0.0},
            bottle_other_robot_force={_TARGET: other_robot_force, _OTHER: 0.0},
            tote_pad_forces=((0.0, 0.0), (0.0, 0.0)),
            tote_source_force=2.8,
            tote_dest_force=0.0,
            tote_other_robot_force=0.0,
            robot_fixture_force=0.0,
            left_foot_force=180.0,
            right_foot_force=180.0,
        )
        priv = PrivilegedSnapshot(
            tick=i,
            sim_time=i * 0.02,
            pelvis_pos_world=np.array([-0.15, 0.52, pelvis_z], dtype=np.float64),
            pelvis_quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
            source_height_m=source_z,
            dest_height_m=0.777,
            tote=_pose((-0.60, 0.52, source_z), (0.45, 0.0, -0.068)),
            bottles={
                _TARGET: _pose((-0.55, 0.30, source_z + lift_m), (0.40, 0.22, lift_m - 0.068)),
                _OTHER: _pose((-0.63, 0.21, source_z), (0.48, 0.31, -0.068), tilt_deg=other_tilt_deg),
            },
            contacts=contacts,
        )
        records.append(
            TickRecord(
                tick=i,
                sim_time=i * 0.02,
                proprio=_proprio(i * 0.02, (0.40, 0.22, lift_m)),
                privileged=priv,
                target=None,
                policy_active=True,
            )
        )
    return EpisodeResult(
        goal=SkillGoal(verb="pick", target_id=_TARGET, hand=0),
        config=_dummy_config(),  # type: ignore[arg-type]
        completed_by_policy=fault is None,
        fault=fault,
        ticks=tuple(records),
        decision_count=7,
        elapsed_sim_s=n_ticks * 0.02,
    )


def test_nominal_physics_snapshot_prevents_compounding_across_resets() -> None:
    xml = """
    <mujoco>
      <worldbody>
        <body name="box" pos="0 0 1">
          <joint name="slide" type="slide" axis="0 0 1"/>
          <geom name="g" type="box" size="0.1 0.1 0.1" mass="1.5" friction="0.8 0.005 0.0001"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="m" joint="slide" forcelimited="true" forcerange="-20 20"/>
      </actuator>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    snap = NominalPhysicsSnapshot.capture(model)

    # Mutate physics arrays in-place as _stage() does, then restore across 5 cycles.
    for scale in (1.3, 0.7, 1.5, 0.85, 1.2):
        snap.restore(model, data)
        assert model.body_mass[1] == pytest.approx(1.5)
        assert model.geom_friction[0, 0] == pytest.approx(0.8)
        assert model.actuator_forcerange[0, 1] == pytest.approx(20.0)
        model.body_mass[1] *= scale
        model.body_inertia[1] *= scale
        model.geom_friction[0, 0] *= scale
        model.actuator_forcerange[0] *= scale
        model.geom_priority[0] = 5

    snap.restore(model, data)
    assert model.body_mass[1] == pytest.approx(1.5)
    assert model.geom_friction[0, 0] == pytest.approx(0.8)
    assert model.actuator_forcerange[0, 1] == pytest.approx(20.0)
    assert int(model.geom_priority[0]) == 0


def test_grade_pick_enforces_strict_physical_requirements() -> None:
    # Clean bilateral hold above rim passes.
    good = grade_pick(_synthetic_pick_episode(), case_id="clean")
    assert good.passed and good.pinch_hand == 0 and good.sustained_hold_s >= 0.50

    # Single-pad scoop (zero force on finger 2) must fail!
    one_pad = grade_pick(_synthetic_pick_episode(left_pads=(15.0, 0.0)), case_id="scoop")
    assert not one_pad.passed

    # Below rim clearance (< 0.14 m) must fail!
    low = grade_pick(_synthetic_pick_episode(lift_m=0.10), case_id="low")
    assert not low.passed

    # Non-pad robot assistance must fail!
    palm_help = grade_pick(_synthetic_pick_episode(other_robot_force=2.0), case_id="palm")
    assert not palm_help.passed

    # Knocking a neighboring bottle must fail!
    knock = grade_pick(_synthetic_pick_episode(other_tilt_deg=50.0), case_id="knock")
    assert not knock.passed

    # Too-short hold (< 0.50 s) must fail!
    short = grade_pick(_synthetic_pick_episode(n_ticks=15), case_id="short")
    assert not short.passed

    # Robot falling must fail!
    fall = grade_pick(_synthetic_pick_episode(pelvis_z=0.50), case_id="fall")
    assert not fall.passed


def test_grade_place_and_carry_basic_outcomes() -> None:
    source_z = 0.725
    dest_z = 0.777
    tote_pose = _pose((1.253, 0.52, dest_z), (0.4, 0.0, 0.0))
    inside_a = _pose((1.253, 0.52, dest_z + 0.01), (0.4, 0.0, 0.0))
    inside_b = _pose((1.253 + 0.04, 0.52, dest_z + 0.01), (0.4, 0.0, 0.0))
    contacts = ContactSummary(
        bottle_pad_forces={_TARGET: ((0.0, 0.0), (0.0, 0.0)), _OTHER: ((0.0, 0.0), (0.0, 0.0))},
        bottle_source_force={_TARGET: 0.0, _OTHER: 0.0},
        bottle_tote_floor_force={_TARGET: 0.8, _OTHER: 0.8},
        bottle_other_robot_force={_TARGET: 0.0, _OTHER: 0.0},
        tote_pad_forces=((0.0, 0.0), (0.0, 0.0)),
        tote_source_force=0.0,
        tote_dest_force=4.5,
        tote_other_robot_force=0.0,
        robot_fixture_force=0.0,
        left_foot_force=180.0,
        right_foot_force=180.0,
    )
    priv = PrivilegedSnapshot(
        tick=0,
        sim_time=1.0,
        pelvis_pos_world=np.array([0.85, 0.52, 0.79], dtype=np.float64),
        pelvis_quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
        source_height_m=source_z,
        dest_height_m=dest_z,
        tote=tote_pose,
        bottles={_TARGET: inside_a, _OTHER: inside_b},
        contacts=contacts,
    )
    ep = EpisodeResult(
        goal=SkillGoal(verb="place", target_id=_TARGET, hand=0),
        config=_dummy_config(),  # type: ignore[arg-type]
        completed_by_policy=True,
        fault=None,
        ticks=(
            TickRecord(
                tick=0,
                sim_time=1.0,
                proprio=_proprio(1.0, (0.2, 0.25, 0.0)),
                privileged=priv,
                target=None,
                policy_active=False,
            ),
        ),
        decision_count=1,
        elapsed_sim_s=1.0,
    )
    place_grade = grade_place(ep, case_id="place_ok", expected_in_tote=(_TARGET, _OTHER))
    assert place_grade.passed and place_grade.retained_bottles == 2
    carry_grade = grade_carry(ep, case_id="carry_ok")
    assert carry_grade.passed and carry_grade.bottles_inside_tote == 2


def test_pick_teacher_enters_recover_when_close_gets_zero_pinch() -> None:
    teacher = PrivilegedPickTeacher()
    goal = SkillGoal(verb="pick", target_id=_TARGET, hand=0)
    bottle_pelvis = (0.38, 0.25, -0.068)
    start_proprio = _proprio(0.0, (0.15, 0.20, -0.20))
    teacher.reset(goal, start_proprio)

    def make_priv(t: float, pinch: float = 0.0) -> PrivilegedSnapshot:
        contacts = ContactSummary(
            bottle_pad_forces={_TARGET: ((pinch, pinch), (0.0, 0.0))},
            bottle_source_force={_TARGET: 0.8},
            bottle_tote_floor_force={_TARGET: 0.0},
            bottle_other_robot_force={_TARGET: 0.0},
            tote_pad_forces=((0.0, 0.0), (0.0, 0.0)),
            tote_source_force=2.8,
            tote_dest_force=0.0,
            tote_other_robot_force=0.0,
            robot_fixture_force=0.0,
            left_foot_force=180.0,
            right_foot_force=180.0,
        )
        return PrivilegedSnapshot(
            tick=int(t * 50),
            sim_time=t,
            pelvis_pos_world=np.array([-0.15, 0.52, 0.793], dtype=np.float64),
            pelvis_quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
            source_height_m=0.725,
            dest_height_m=0.777,
            tote=_pose((-0.60, 0.52, 0.725), (0.45, 0.0, -0.068)),
            bottles={_TARGET: _pose((-0.53, 0.27, 0.725), bottle_pelvis)},
            contacts=contacts,
        )

    # Walk teacher through clear_raise -> pre_approach -> insert -> close with zero pinch -> recover!
    seen_phases: list[str] = []
    current_grip = np.array([0.15, 0.20, -0.20], dtype=np.float64)
    current_open = 1.0
    for step in range(80):
        t = step * 0.1
        prop = _proprio(t, tuple(current_grip), openings=(current_open, 1.0))
        action = teacher.act(prop, privileged=make_priv(t, pinch=0.0))
        seen_phases.append(teacher.phase)
        # Follow commanded grip smoothly to advance through phases.
        target_g = action.wrists[0] + np.array([0.154, 0.0, 0.0])
        current_grip = 0.5 * current_grip + 0.5 * target_g
        current_open = action.openings[0]
        if teacher.phase == "recover":
            break

    assert "clear_raise" in seen_phases
    assert "pre_approach" in seen_phases
    assert "insert" in seen_phases
    assert "close" in seen_phases
    assert teacher.phase == "recover"
    assert teacher.retry_count == 1
    assert Path(__file__).is_file()


def test_place_teacher_progresses_cleanly_on_front_and_back_slots() -> None:
    for slot_xy in ((-0.084, -0.0387), (0.0, 0.0387)):
        teacher = PrivilegedPlaceTeacher()
        goal = SkillGoal(
            verb="place",
            target_id=_TARGET,
            hand=0,
            metadata={"slot_local_xy": slot_xy},
        )
        start_g = (0.35, 0.22, 0.16)
        teacher.reset(goal, _proprio(0.0, start_g, openings=(0.0, 1.0)))

        seen: list[str] = []
        grip = np.array(start_g, dtype=np.float64)
        bottle_p = grip - np.array([0.0, 0.0, 0.088], dtype=np.float64)
        tote_p = np.array([0.44, 0.0, -0.068], dtype=np.float64)
        tote_q = np.array([np.cos(np.pi / 4), 0.0, 0.0, np.sin(np.pi / 4)], dtype=np.float64)
        done = False
        for step in range(120):
            t = step * 0.1
            releasing = teacher.phase in ("release", "withdraw_up")
            if releasing:
                bottle_p = np.array([tote_p[0] + slot_xy[1], tote_p[1] - slot_xy[0], tote_p[2] + 0.009])
            else:
                bottle_p = grip - np.array([0.0, 0.0, 0.088], dtype=np.float64)
            pads = ((0.0, 0.0), (0.0, 0.0)) if releasing else ((15.0, 15.0), (0.0, 0.0))
            tf = 0.9 if releasing else 0.0
            contacts = ContactSummary(
                bottle_pad_forces={_TARGET: pads, _OTHER: ((0.0, 0.0), (0.0, 0.0))},
                bottle_source_force={_TARGET: 0.0, _OTHER: 0.0},
                bottle_tote_floor_force={_TARGET: tf, _OTHER: 0.8},
                bottle_other_robot_force={_TARGET: 0.0, _OTHER: 0.0},
                tote_pad_forces=((0.0, 0.0), (0.0, 0.0)),
                tote_source_force=2.8,
                tote_dest_force=0.0,
                tote_other_robot_force=0.0,
                robot_fixture_force=0.0,
                left_foot_force=180.0,
                right_foot_force=180.0,
            )
            tote_snap = BodyPoseSnapshot(
                pos_world=np.array([-0.60, 0.52, 0.725], dtype=np.float64),
                quat_wxyz_world=tote_q,
                pos_pelvis=tote_p,
                quat_wxyz_pelvis=np.array([np.cos(-np.pi / 4), 0.0, 0.0, np.sin(-np.pi / 4)], dtype=np.float64),
                lin_vel_world=np.zeros(3, dtype=np.float64),
                tilt_deg=0.0,
            )
            bottle_w = np.array([-0.60, 0.52, 0.725 + float(bottle_p[2] - tote_p[2])], dtype=np.float64)
            bottle_snap = BodyPoseSnapshot(
                pos_world=bottle_w,
                quat_wxyz_world=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
                pos_pelvis=bottle_p,
                quat_wxyz_pelvis=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
                lin_vel_world=np.zeros(3, dtype=np.float64),
                tilt_deg=0.0,
            )
            priv = PrivilegedSnapshot(
                tick=step * 5,
                sim_time=t,
                pelvis_pos_world=np.array([-0.15, 0.52, 0.793], dtype=np.float64),
                pelvis_quat_wxyz=np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64),
                source_height_m=0.725,
                dest_height_m=0.777,
                tote=tote_snap,
                bottles={_TARGET: bottle_snap},
                contacts=contacts,
            )
            prop = SkillProprioception(
                ts=t,
                encoder_q=np.zeros(29, dtype=np.float64),
                wrists=np.array([grip - [0.154, 0.0, 0.0], [0.02, -0.25, -0.10]]),
                wrist_quat=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]),
                grips=np.array([grip, [0.18, -0.25, -0.10]]),
                openings=(1.0 if releasing else 0.45, 1.0),
                finger_shaft_rad=(5.2 if releasing else 3.85, 5.4),
                finger_effort=(0.0, 0.0),
                torso_pitch=0.0,
            )
            action = teacher.act(prop, privileged=priv)
            seen.append(teacher.phase)
            grip = 0.4 * grip + 0.6 * (action.wrists[0] + np.array([0.154, 0.0, 0.0]))
            if action.done:
                done = True
                break
        assert done
        for expected_phase in ("carry_over", "align_above", "lower", "release", "withdraw_up"):
            assert expected_phase in seen


def test_carry_teacher_progresses_through_locomotion_and_release() -> None:
    teacher = PrivilegedCarryTeacher()
    goal = SkillGoal(verb="carry", target_id=_TOTE, hand=None, metadata={"goal_xy_m": (1.253, 0.52)})
    left_g = np.array([0.20, 0.25, -0.10], dtype=np.float64)
    right_g = np.array([0.20, -0.25, -0.10], dtype=np.float64)
    teacher.reset(goal, _proprio(0.0, tuple(left_g), tuple(right_g), openings=(0.58, 0.58)))

    pelvis_xy = np.array([-0.152, 0.520], dtype=np.float64)
    pelvis_yaw = float(np.pi)
    tote_world = np.array([-0.60, 0.52, 0.725], dtype=np.float64)
    seen: list[str] = []
    saw_nonzero_drive = False
    done = False

    for step in range(260):
        t = step * 0.1
        pelvis_pos = np.array([pelvis_xy[0], pelvis_xy[1], 0.793], dtype=np.float64)
        pelvis_q = np.array([np.cos(pelvis_yaw / 2), 0.0, 0.0, np.sin(pelvis_yaw / 2)], dtype=np.float64)
        p_rot = Rotation.from_euler("z", pelvis_yaw)

        held = teacher.phase in ("lift_tuck", "back_up", "turn_around", "walk_dest", "align_dest", "lower_dest")
        closing = teacher.phase == "rim_close"
        releasing = teacher.phase in ("release", "withdraw_up")
        if held:
            mid_g = 0.5 * (left_g + right_g)
            tote_p = mid_g - np.array([0.0, 0.0, 0.090], dtype=np.float64)
            tote_world = pelvis_pos + p_rot.apply(tote_p)
            if teacher.phase == "lower_dest":
                tote_world[2] = min(tote_world[2], 0.777)
        elif releasing:
            tote_world = np.array([1.253, 0.520, 0.777], dtype=np.float64)

        tote_p = p_rot.inv().apply(tote_world - pelvis_pos)
        tote_q_w = np.array([np.cos(np.pi / 4), 0.0, 0.0, np.sin(np.pi / 4)], dtype=np.float64)
        tote_q_p = (p_rot.inv() * Rotation.from_quat(tote_q_w, scalar_first=True)).as_quat(scalar_first=True)
        pad_f = ((10.0, 10.0), (10.0, 10.0)) if (held or closing) else ((0.0, 0.0), (0.0, 0.0))
        dest_f = 5.0 if (releasing or (teacher.phase == "lower_dest" and tote_world[2] <= 0.785)) else 0.0
        src_f = 0.0 if (held or releasing) else 4.0

        contacts = ContactSummary(
            bottle_pad_forces={_TARGET: ((0.0, 0.0), (0.0, 0.0))},
            bottle_source_force={_TARGET: 0.0},
            bottle_tote_floor_force={_TARGET: 0.8},
            bottle_other_robot_force={_TARGET: 0.0},
            tote_pad_forces=pad_f,
            tote_source_force=src_f,
            tote_dest_force=dest_f,
            tote_other_robot_force=0.0,
            robot_fixture_force=0.0,
            left_foot_force=180.0,
            right_foot_force=180.0,
        )
        tote_snap = BodyPoseSnapshot(
            pos_world=tote_world,
            quat_wxyz_world=tote_q_w,
            pos_pelvis=tote_p,
            quat_wxyz_pelvis=tote_q_p,
            lin_vel_world=np.zeros(3, dtype=np.float64),
            tilt_deg=0.0,
        )
        priv = PrivilegedSnapshot(
            tick=step * 5,
            sim_time=t,
            pelvis_pos_world=pelvis_pos,
            pelvis_quat_wxyz=pelvis_q,
            source_height_m=0.725,
            dest_height_m=0.777,
            tote=tote_snap,
            bottles={
                _TARGET: _pose(
                    tuple(tote_world + np.array([0.0, 0.0, 0.009])), tuple(tote_p)
                )
            },
            contacts=contacts,
        )
        prop = _proprio(t, tuple(left_g), tuple(right_g), openings=(0.0 if held else 0.58, 0.0 if held else 0.58))
        action = teacher.act(prop, privileged=priv)
        seen.append(teacher.phase)
        if np.linalg.norm(action.drive) > 0.05:
            saw_nonzero_drive = True
        # Advance synthetic wrists & base smoothly
        from dimos.robot.unitree.g1.skill_control import wrist_to_grip
        cmd_g = wrist_to_grip(action.wrists, action.wrist_quat)
        left_g = 0.35 * left_g + 0.65 * cmd_g[0]
        right_g = 0.35 * right_g + 0.65 * cmd_g[1]
        v_world = p_rot.apply(np.array([action.drive[0], action.drive[1], 0.0]))
        pelvis_xy = pelvis_xy + v_world[:2] * 0.1
        pelvis_yaw = float((pelvis_yaw + action.drive[2] * 0.1 + np.pi) % (2 * np.pi) - np.pi)
        if action.done:
            done = True
            break

    assert done
    assert saw_nonzero_drive
    for expected_phase in (
        "clear_raise",
        "rim_over",
        "rim_lower",
        "rim_close",
        "lift_tuck",
        "back_up",
        "turn_around",
        "walk_dest",
        "align_dest",
        "lower_dest",
        "release",
        "withdraw_up",
    ):
        assert expected_phase in seen
