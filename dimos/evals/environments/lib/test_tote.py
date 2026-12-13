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

from dataclasses import replace

import mujoco
import numpy as np
import pytest

from dimos.evals.environments.lib.placement import PlacementLimits, PlacementSample
from dimos.evals.environments.lib.tote import (
    ToteLimits,
    ToteObserver,
    ToteSample,
    ToteSubstep,
    grade_tote,
    measure_tote_dynamics,
)


@pytest.fixture
def limits():
    return ToteLimits(
        initial_position=(0, 0, 0.72),
        placement=PlacementLimits(
            position=(0, 0.16, 0.72),
            tolerance=(0.03, 0.03, 0.03),
            angle=0.15,
            linear_speed=0.02,
            angular_speed=0.1,
            dwell=1.0,
        ),
    )


@pytest.fixture
def completed():
    rows = []
    for frame in range(151):
        time = frame * 0.02
        holding = frame < 100
        clearance = 0.06 if 20 <= frame < 90 else 0.0
        rows.append(
            ToteSample(
                placement=PlacementSample(
                    time=time,
                    relative_position=(0, 0.16 if frame >= 70 else 0, 0.72 + clearance),
                    relative_quaternion=(1, 0, 0, 0),
                    linear_speed=0,
                    angular_speed=0,
                    support_force=0 if clearance else 8.3,
                    robot_contact=holding,
                ),
                clearance=clearance,
                left_finger_force=10 if holding else 0,
                right_finger_force=10 if holding else 0,
                opening=0 if holding else 1,
                pelvis_height=0.77,
                joint_speed=0,
            )
        )
    return rows


def test_complete_physical_workflow_passes(completed, limits):
    result = grade_tote(completed, limits)
    assert result.success
    assert (result.grasp, result.lift, result.transport, result.released_placement) == (True,) * 4


def test_one_hand_rocking_does_not_count_as_lift(completed, limits):
    rows = [replace(row, right_finger_force=0) for row in completed]
    result = grade_tote(rows, limits)
    assert not result.success
    assert result.reason == "no sustained bilateral finger grasp"


def test_table_supported_motion_does_not_count_as_lift(completed, limits):
    rows = [replace(row, placement=replace(row.placement, support_force=4)) for row in completed]
    result = grade_tote(rows, limits)
    assert not result.lift
    assert result.reason == "no sustained unsupported clearance"


def test_short_peak_clearance_does_not_count_as_lift(completed, limits):
    rows = [replace(row, clearance=0.06 if 20 <= i < 30 else 0) for i, row in enumerate(completed)]
    assert not grade_tote(rows, limits).lift


def test_final_pose_without_carry_does_not_pass(completed, limits):
    rows = [
        replace(
            row,
            placement=replace(
                row.placement, relative_position=(0, 0, row.placement.relative_position[2])
            ),
        )
        if i < 100
        else row
        for i, row in enumerate(completed)
    ]
    result = grade_tote(rows, limits)
    assert not result.transport
    assert result.released_placement
    assert not result.success


def test_drop_is_not_erased_by_successful_final_placement(completed, limits):
    completed[75] = replace(
        completed[75],
        placement=replace(completed[75].placement, robot_contact=False),
        left_finger_force=0,
        right_finger_force=0,
    )
    result = grade_tote(completed, limits)
    assert result.drops == 1
    assert not result.success


@pytest.mark.parametrize("frame", [0, 75, 150])
def test_fall_anywhere_rejects_workflow(completed, limits, frame):
    completed[frame] = replace(completed[frame], pelvis_height=0.2)
    result = grade_tote(completed, limits)
    assert result.falls == 1
    assert not result.success


def test_missing_recording_interval_rejects_workflow(completed, limits):
    del completed[35:38]
    assert grade_tote(completed, limits).reason == "missing or nonmonotonic physical observations"


def test_unreleased_placement_does_not_pass(completed, limits):
    completed[-1] = replace(
        completed[-1], placement=replace(completed[-1].placement, robot_contact=True)
    )
    assert grade_tote(completed, limits).reason == "object still contacts robot"


@pytest.fixture
def observed_tote():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><asset><mesh name="box" vertex="'
        "-.2 -.15 0  -.2 -.15 .2  -.2 .15 0  -.2 .15 .2 "
        '.2 -.15 0  .2 -.15 .2  .2 .15 0  .2 .15 .2"/></asset>'
        '<worldbody><geom type="plane" size="1 1 .1"/>'
        '<body name="tote" pos="0 0 .002"><freejoint/>'
        '<geom type="mesh" mesh="box" mass=".85"/></body>'
        '<body name="robot" mocap="true" pos="1 0 .8">'
        '<body name="left1" pos="0 -.21 0"><geom type="box" size=".05 .02 .02"/></body>'
        '<body name="left2" pos="0 .21 0"><geom type="box" size=".05 .02 .02"/></body>'
        '<body name="right1" pos=".1 -.21 0"><geom type="box" size=".05 .02 .02"/></body>'
        '<body name="right2" pos=".1 .21 0"><geom type="box" size=".05 .02 .02"/></body>'
        "</body></worldbody></mujoco>"
    )
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=500)
    mujoco.mj_forward(model, data)
    observer = ToteObserver(
        model,
        object_body="tote",
        support_body="world",
        robot_roots=["robot"],
        finger_bodies=(("left1", "left2"), ("right1", "right2")),
        pelvis_body="robot",
        joint_velocity_indices=np.array([0], dtype=np.int64),
    )
    observer.set_initial_support(data)
    return model, data, observer


def test_rocking_origin_rise_is_not_bottom_clearance(observed_tote):
    model, data, observer = observed_tote
    initial = data.qpos[2]
    angle = np.pi / 6
    data.qpos[2] += 0.2 * np.sin(angle)
    data.qpos[3:7] = [np.cos(angle / 2), 0, np.sin(angle / 2), 0]
    mujoco.mj_forward(model, data)
    sample = observer.sample(data, opening=0)
    assert data.qpos[2] - initial == pytest.approx(0.1)
    assert sample.clearance == pytest.approx(0, abs=1e-7)
    assert sample.left_finger_force == sample.right_finger_force == 0


def test_translated_tote_reports_actual_bottom_clearance(observed_tote):
    model, data, observer = observed_tote
    data.qpos[2] += 0.06
    mujoco.mj_forward(model, data)
    assert observer.sample(data, opening=1).clearance == pytest.approx(0.06)
    with pytest.raises(RuntimeError, match="fixed for the trial"):
        observer.set_initial_support(data)


def test_substeps_distinguish_pinch_and_support_gaps_from_airborne_motion(
    limits: ToteLimits,
) -> None:
    base = ToteSubstep(0, 0.06, (3, 4), 0, True, 0, np.zeros(2))
    rows = [replace(base, time=0.002 * i) for i in range(10)]
    rows[0] = replace(rows[0], clearance=0, support_force=8.3, opening=1)
    rows[2] = replace(rows[2], finger_forces=(0, 4), torque=np.array([-5.0, 12.0]))
    rows[3] = replace(rows[3], finger_forces=(0, 4), torque=np.array([-5.0, 0.0]))
    rows[5] = replace(rows[5], support_force=8.3)
    for i in range(6, 10):
        rows[i] = replace(
            rows[i], opening=1, finger_forces=(0, 0), robot_contact=False, support_force=8.3
        )
    rows[6] = replace(rows[6], robot_contact=True, support_force=0)
    rows[7] = replace(rows[7], support_force=0)
    rows[9] = replace(rows[9], torque=np.array([9.0, 0.0]))
    result = measure_tote_dynamics(
        rows, timestep=0.002, torque_limits=np.array([[-5.0, 9.0], [-13.0, 10.0]]), limits=limits
    )
    assert result.first_lift_s == 0.002
    assert result.first_support_s == 0.010
    assert result.last_robot_contact_s == result.opening_s == 0.012
    assert result.pinch_interruptions_s == (0.004,)
    assert result.support_interruptions_after_opening_s == (0.004,)
    assert result.unsupported_s == (0.002,)
    assert result.seconds_at_limit == (0.006, 0.002)
    assert result.longest_limit_seconds == (0.004, 0.002)
    assert result.peak_torque_ratio == 1.2
    assert result.over_limit_joint_steps == 1


def test_substeps_do_not_invent_progress_without_a_lift(limits: ToteLimits) -> None:
    start = ToteSubstep(0, 0, (0, 0), 8.3, False, 1, np.zeros(1))
    torques = np.array([[-4.0, 3.0]])
    result = measure_tote_dynamics([start], timestep=0.002, torque_limits=torques, limits=limits)
    assert result.first_lift_s is None and result.first_support_s is None
    assert result.opening_s is None and result.unsupported_s == ()
    with pytest.raises(ValueError, match="irregular"):
        measure_tote_dynamics([start, start], timestep=0.002, torque_limits=torques, limits=limits)
    with pytest.raises(ValueError, match="signed limits"):
        measure_tote_dynamics(
            [start], timestep=0.002, torque_limits=np.zeros((1, 2)), limits=limits
        )


def test_a_gradual_release_still_counts_gaps_before_the_jaws_are_open(limits: ToteLimits) -> None:
    base = ToteSubstep(0, 0.06, (3, 4), 0, True, 0, np.zeros(2))
    rows = [base, replace(base, time=0.002, support_force=8.3)]
    rows.extend(
        replace(base, time=0.004 + i * 0.002, opening=value, support_force=0 if i < 2 else 8.3)
        for i, value in enumerate((0.05, 0.5, 0.92, 1.0))
    )
    result = measure_tote_dynamics(
        rows, timestep=0.002, torque_limits=np.array([[-5.0, 5.0], [-5.0, 5.0]]), limits=limits
    )
    assert result.release_start_s == 0.004
    assert result.opening_s == 0.008
    assert result.support_interruptions_from_release_s == (0.004,)
    assert result.support_interruptions_after_opening_s == ()
    assert result.unsupported_s == ()


def test_reach_contact_is_separate_from_pinch_release_and_partial_clips(limits: ToteLimits) -> None:
    initial = ToteSubstep(0, 0, (0, 0), 8.3, False, 1, np.zeros(1))
    rows = [
        initial,
        replace(initial, time=0.002, robot_contact=True, support_force=21.4),
        replace(initial, time=0.004),
        replace(initial, time=0.006, opening=0.96, robot_contact=True, support_force=26),
        replace(initial, time=0.008, opening=0, robot_contact=True, support_force=34),
        replace(initial, time=0.010, opening=1, robot_contact=True, support_force=29),
    ]
    torques = np.array([[-5.0, 5.0]])
    result = measure_tote_dynamics(rows, timestep=0.002, torque_limits=torques, limits=limits)
    assert result.preclose_contact_s == 0.002
    assert result.preclose_peak_support_n == 21.4
    clip = measure_tote_dynamics(rows[4:], timestep=0.002, torque_limits=torques, limits=limits)
    assert clip.preclose_contact_s is None
    assert clip.preclose_peak_support_n is None
