# Copyright 2026-2027 Dimensional Inc.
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

import pytest

from dimos.core.module import Module
from dimos.sim2.publication import PublicationRate, PublicationRateConfig


@pytest.fixture
def owner():
    module = Module(instance_name="sensor")
    yield module
    module.dispose()


@pytest.fixture
def warning(mocker):
    return mocker.patch("dimos.sim2.publication.logger.warning")


def test_slow_output_reports_rate_and_shortfall_after_loading(owner, publication_clock, warning):
    rate = PublicationRate(owner, "camera", 50)
    publication_clock.advance_to(120)
    warning.assert_not_called()
    for _ in range(125):
        rate.received()  # Only the first input starts the window.
        rate.published()
    publication_clock.advance_to(125)
    warning.assert_not_called()
    rate.received()
    warning.assert_called_once_with(
        "Sim2 output is below its requested publication rate",
        module="sensor",
        output="camera",
        requested_hz=50,
        actual_hz=25,
        published=125,
        publication_shortfall=125,
        window_s=PublicationRateConfig().window_s,
    )


@pytest.mark.parametrize("count", [225, 250, 300])
def test_tolerable_jitter_and_faster_output_do_not_warn(owner, publication_clock, warning, count):
    rate = PublicationRate(owner, "observations", 50)
    rate.received()
    for _ in range(count):
        rate.published()
    publication_clock.advance_to(5)
    rate.received()
    warning.assert_not_called()


def test_a_stalled_output_warns_once_while_its_inputs_keep_arriving(
    owner, publication_clock, warning
):
    rate = PublicationRate(owner, "imu", 200)
    rate.received()
    publication_clock.advance_to(4.99)
    rate.received()
    warning.assert_not_called()
    publication_clock.advance_to(5)
    rate.received()
    assert warning.call_count == 1
    assert warning.call_args.kwargs["actual_hz"] == 0
    assert warning.call_args.kwargs["publication_shortfall"] == 1000
    for second in range(10, 60, 5):
        publication_clock.advance_to(second)
        rate.received()
    assert warning.call_count == 1


def test_no_input_means_nothing_is_owed(owner, publication_clock, warning):
    rate = PublicationRate(owner, "imu", 200)
    rate.received()
    publication_clock.advance_to(100)
    warning.assert_not_called()


def test_a_slowdown_after_recovery_warns_again(owner, publication_clock, warning):
    rate = PublicationRate(owner, "lidar", 10)
    rate.received()
    publication_clock.advance_to(5)
    rate.received()
    assert warning.call_count == 1
    for _ in range(50):
        rate.published()
    publication_clock.advance_to(10)
    rate.received()
    assert warning.call_count == 1
    publication_clock.advance_to(15)
    rate.received()
    assert warning.call_count == 2


def test_low_frequency_output_has_enough_samples_before_warning(owner, publication_clock, warning):
    rate = PublicationRate(owner, "slow_camera", 0.2)
    rate.received()
    publication_clock.advance_to(49)
    rate.received()
    warning.assert_not_called()
    for _ in range(9):
        rate.published()
    publication_clock.advance_to(50)
    rate.received()
    warning.assert_not_called()
    publication_clock.advance_to(100)
    rate.received()
    assert warning.call_args.kwargs["publication_shortfall"] == 10
    assert warning.call_args.kwargs["window_s"] == 50


def test_each_camera_is_checked_against_its_own_rate(owner, publication_clock, warning):
    fast = PublicationRate(owner, "camera_a", 50)
    slow = PublicationRate(owner, "camera_b", 15)
    fast.received()
    slow.received()
    for _ in range(250):
        fast.published()
    for _ in range(25):
        slow.published()
    publication_clock.advance_to(5)
    fast.received()
    slow.received()
    assert warning.call_count == 1
    assert warning.call_args.kwargs["output"] == "camera_b"
    assert warning.call_args.kwargs["requested_hz"] == 15
    assert warning.call_args.kwargs["actual_hz"] == 5
