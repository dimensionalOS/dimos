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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("mujoco")
import mujoco

from dimos.evals.environments.lib.arrival import (
    ArrivalGate,
    ArrivalLimits,
    ArrivalObserver,
    ArrivalSample,
)


@pytest.fixture
def limits():
    return ArrivalLimits(0.015, 0.1, 0.03, 0.1, dwell=0.1, timeout=0.3)


@pytest.fixture
def sample():
    return ArrivalSample(0.0, (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0))


@pytest.mark.parametrize(
    "changes,finished,reason",
    [
        ({}, False, "reference is still advancing"),
        ({"position_errors": (0.2055, 0.1909)}, True, "body outside position tolerance"),
        ({"position_errors": (0.0, 0.02)}, True, "body outside position tolerance"),
        ({"orientation_errors": (0.0, 0.11)}, True, "body outside orientation tolerance"),
        ({"linear_speeds": (0.04, 0.0)}, True, "body has not settled"),
        ({"angular_speeds": (0.0, 0.2)}, True, "body has not settled"),
    ],
)
def test_time_completion_cannot_advance_a_stage_without_both_bodies_arriving(
    limits, sample, changes, finished, reason
):
    gate = ArrivalGate(start_time=0, bodies=2, limits=limits)
    results = [
        gate.update(replace(sample, time=float(t), **changes), reference_finished=finished)
        for t in np.arange(16) * 0.02
    ]
    assert {result.state for result in results[:-1]} == {"waiting"}
    assert results[-1].state == "failed"
    assert results[-1].reason == "arrival timeout: " + reason
    assert gate.update(replace(sample, time=0.32), reference_finished=True) == results[-1]


def test_dwell_starts_only_after_reference_and_physical_arrival(limits, sample):
    gate = ArrivalGate(start_time=0, bodies=2, limits=limits)
    for t in (0, 0.02, 0.04):
        assert gate.update(replace(sample, time=t), reference_finished=False).state == "waiting"
    for t in (0.06, 0.08, 0.10, 0.12, 0.14):
        assert gate.update(replace(sample, time=t), reference_finished=True).state == "waiting"
    result = gate.update(replace(sample, time=0.16), reference_finished=True)
    assert result.state == "arrived"
    assert result.dwell == pytest.approx(0.1)


@pytest.mark.parametrize("gap", [False, True])
def test_pose_interruption_or_missing_observations_reset_dwell(limits, sample, gap):
    gate = ArrivalGate(start_time=0, bodies=2, limits=limits)
    for t in (0, 0.02, 0.04):
        gate.update(replace(sample, time=t), reference_finished=True)
    if not gap:
        result = gate.update(
            replace(sample, time=0.06, position_errors=(0.03, 0)), reference_finished=True
        )
        assert result.dwell == 0
    for t in (0.10, 0.12, 0.14, 0.16, 0.18):
        assert gate.update(replace(sample, time=t), reference_finished=True).state == "waiting"
    assert gate.update(replace(sample, time=0.20), reference_finished=True).state == "arrived"


@pytest.mark.parametrize("stamp", [0, -0.02, float("nan"), float("inf")])
def test_bad_clocks_latch_failure(limits, sample, stamp):
    gate = ArrivalGate(start_time=0, bodies=2, limits=limits)
    gate.update(sample, reference_finished=True)
    result = gate.update(replace(sample, time=stamp), reference_finished=True)
    assert (result.state, result.reason) == ("failed", "invalid arrival clock")


@pytest.mark.parametrize("errors", [(), (0.0,), (0.0, -1.0), (0.0, float("nan"))])
def test_missing_or_invalid_body_measurements_fail(limits, sample, errors):
    result = ArrivalGate(start_time=0, bodies=2, limits=limits).update(
        replace(sample, position_errors=errors), reference_finished=True
    )
    assert (result.state, result.reason) == ("failed", "invalid arrival observation")


def test_a_large_gap_cannot_extend_the_original_deadline(limits, sample):
    gate = ArrivalGate(start_time=0, bodies=2, limits=limits)
    gate.update(sample, reference_finished=True)
    result = gate.update(replace(sample, time=10.0), reference_finished=True)
    assert (result.state, result.reason) == ("failed", "arrival deadline exceeded")


def test_arrival_exactly_at_deadline_is_accepted(limits, sample):
    gate = ArrivalGate(start_time=0, bodies=2, limits=replace(limits, timeout=0.1))
    for t in (0, 0.02, 0.04, 0.06, 0.08):
        gate.update(replace(sample, time=t), reference_finished=True)
    assert gate.update(replace(sample, time=0.1), reference_finished=True).state == "arrived"


@pytest.mark.parametrize("changes", [{"position": 0}, {"angle": float("nan")}, {"timeout": 0.05}])
def test_invalid_limits_are_rejected(limits, changes):
    with pytest.raises(ValueError, match="Arrival limits"):
        replace(limits, **changes)


@pytest.fixture
def physics():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="wrist" pos="1 2 3"><freejoint/>'
        '<geom type="box" size=".05 .05 .05"/></body></worldbody></mujoco>'
    )
    return model, mujoco.MjData(model)


def test_observer_uses_actual_body_pose_and_velocity_with_fixed_endpoints(physics):
    model, data = physics
    targets = np.array([[1.0, 2.0, 3.0]])
    observer = ArrivalObserver(
        model, bodies=["wrist"], positions=targets, quaternions=[[-1, 0, 0, 0]]
    )
    targets[:] = 99
    data.qpos[:3] += [0.03, 0.04, 0]
    data.qpos[3:7] = Rotation.from_euler("z", 0.2).as_quat(scalar_first=True)
    data.qvel[:] = [0.03, 0.04, 0, 0, 0, 0.1]
    mujoco.mj_forward(model, data)
    sample = observer.sample(data)
    assert sample.position_errors == pytest.approx((0.05,))
    assert sample.orientation_errors == pytest.approx((0.2,))
    assert sample.linear_speeds == pytest.approx((0.05,))
    assert sample.angular_speeds == pytest.approx((0.1,))


@pytest.mark.parametrize("quaternion", [[0, 0, 0, 0], [1, 0, 0, float("nan")], [2, 0, 0, 0]])
def test_observer_rejects_malformed_endpoints(physics, quaternion):
    model, _ = physics
    with pytest.raises(ValueError, match="unit poses"):
        ArrivalObserver(model, bodies=["wrist"], positions=[[0, 0, 0]], quaternions=[quaternion])
