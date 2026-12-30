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

"""The Airy twin's scan pattern and returns."""

from dataclasses import replace

import numpy as np
import pytest

from dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy import M20AirySimConfig
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.simulation.sensors.airy import pattern as airy

SWEEP_NS = round(NS_PER_SECOND / airy.FRAME_RATE)


def test_a_whole_sweep_is_every_beam_at_every_kept_step():
    directions, offsets, channels = AiryScan(keep_every=5).rays(0, SWEEP_NS)
    assert len(directions) == airy.AZIMUTH_STEPS // 5 * airy.BEAMS
    assert np.allclose(np.linalg.norm(directions, axis=1), 1.0)
    assert offsets.min() >= 0 and offsets.max() < SWEEP_NS
    assert set(np.unique(channels)) == set(range(airy.BEAMS))


def test_consecutive_spans_continue_the_sweep():
    first, _, _ = AiryScan(keep_every=1).rays(0, SWEEP_NS // 2)
    second, _, _ = AiryScan(keep_every=1).rays(SWEEP_NS // 2, SWEEP_NS // 2)
    whole, _, _ = AiryScan(keep_every=1).rays(0, SWEEP_NS)
    assert np.allclose(np.r_[first, second], whole)


def test_returns_drop_blind_far_and_grazing_hits():
    returns = AiryReturns()
    rng = np.random.default_rng(0)
    ranges = np.array([0.05, 5.0, 50.0, 5.0])
    cosine = np.array([1.0, 1.0, 1.0, 0.0])
    measured = returns.measure(ranges, cosine, rng)
    assert measured[0] < 0 and measured[2] < 0 and measured[3] < 0
    assert abs(measured[1] - 5.0) < 0.1


def _azimuth_steps(scan: AiryScan, sweep: int) -> set[int]:
    _, offsets, _ = scan.rays(sweep * SWEEP_NS, SWEEP_NS)
    step_ns = SWEEP_NS / airy.AZIMUTH_STEPS
    return {round(offset / step_ns) for offset in offsets}


@pytest.mark.parametrize("keep_every", [2, 4, 5, 19, 20, 30])
def test_decimated_sweeps_rotate_until_every_azimuth_is_cast(keep_every):
    """Every 20th of 900 steps once cast the same rays each sweep; the kept steps now move each sweep, whatever divides 900."""
    scan = AiryScan(keep_every=keep_every)
    sweeps = [_azimuth_steps(scan, k) for k in range(keep_every)]
    assert sweeps[0] != sweeps[1]
    assert set().union(*sweeps) == set(range(airy.AZIMUTH_STEPS))
    assert all(len(s) <= -(-airy.AZIMUTH_STEPS // keep_every) for s in sweeps)


def test_detection_range_grows_as_the_root_of_reflectivity_up_to_the_spec():
    model = AiryReturns().model
    np.testing.assert_allclose(
        model.detection_range([0.1, 0.2, 0.4, 0.9]), [30, 30 * 2**0.5, 60, 60]
    )


@pytest.mark.parametrize(
    ("reflectivity", "farthest"), [(0.1, 30.0), (0.2, 30 * 2**0.5), (0.9, 60.0)]
)
def test_a_target_returns_out_to_its_reflectivitys_range(reflectivity, farthest):
    returns = AiryReturns(replace(AiryReturns().model, default_reflectivity=reflectivity))
    ranges = np.array([farthest - 0.5, farthest + 0.5])
    measured = returns.measure(ranges, np.ones(2), np.random.default_rng(0))
    assert measured[0] > 0 and measured[1] < 0


def test_the_twins_surface_reflectivity_sets_its_returns_range():
    for reflectivity, reach in ((0.1, 30.0), (0.4, 60.0)):
        sensor = M20AirySimConfig.model_validate({"surface_reflectivity": reflectivity}).sensor
        returns = sensor.response()
        measured = returns.measure(
            np.array([reach - 0.5, reach + 0.5]), np.ones(2), np.random.default_rng(0)
        )
        assert measured[0] > 0 and measured[1] < 0
