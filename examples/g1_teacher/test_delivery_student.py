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

"""Sensor-only actions and training groups for staged imitation."""

from delivery_motion import Follower, Reach
from delivery_student import Selector, gap_target
import numpy as np
from placement import InHand, place_from
from test_delivery_motion import pick, reference
from train_student import Comparison, distill

from dimos.robot.unitree.g1.body_reference import BodyTarget


def test_policy_selects_from_observation_and_ignores_teacher_reward_at_execution() -> None:
    panels = [
        Comparison(str(i), "pick", 5, [x], {"far": float(x > 0), "near": float(x < 0)})
        for i, x in enumerate([-3.0, -2.0, 2.0, 3.0])
    ]
    model, report = distill(panels, penalty=0.1)
    selector = Selector(**model)
    assert report["held_return"] == 1
    assert selector.decide("pick", 5, 8000, np.array([1.0])).action == "far"
    assert selector.decide("pick", 5, 8000, np.array([-1.0])).action == "near"
    fixed, _ = distill(panels, penalty=0.1, constant=True)
    np.testing.assert_array_equal(fixed["coefficients"][:-1], [[0.0, 0.0]])


def test_late_loaded_gap_tracks_the_neighbour_on_each_side() -> None:
    local = np.zeros((6, 2))
    local[3, 0] = 0.01
    local[0, 1] = 0.035
    local[1, 1] = 0.045
    right = gap_target(4, local, np.ones(6))
    left = gap_target(5, local, np.ones(6))
    np.testing.assert_allclose(right.pocket, [0.0865, -0.04, 0.048])
    np.testing.assert_allclose(left.pocket, [-0.0765, -0.035, 0.048])
    assert gap_target(4, local, np.zeros(6)).pocket[:2] == (0.075, -0.043)


def test_release_leads_the_reference_by_the_time_to_travel_to_the_chamber() -> None:
    s = pick()
    s.ticks.update(clear=715, retract=795)
    style = gap_target(2, np.zeros((6, 2)), np.ones(6))
    body = reference()
    targets: list[BodyTarget | None] = [body] * 800
    follower = place_from(Follower(s, targets, Reach()), targets, style)
    view = InHand(
        np.eye(3),
        np.zeros((2, 3)),
        np.zeros(3),
        np.eye(3),
        np.zeros(3),
        np.eye(3),
        np.array([0.0, 0.0, 1.0]),
    )
    commands = {i: follower.command(i, body, view).openings for i in range(465, 790)}
    first = s.ticks["release"] - style.open_lead
    assert first < s.ticks["release"]
    assert commands[first - 1] == (1.0, 1.0)
    assert commands[first] == (1.0, style.opening)
    assert commands[s.ticks["release"] + 148] == (1.0, 1.0)


def test_pickup_tuning_ends_at_the_handoff_but_its_servo_correction_continues() -> None:
    s = pick()
    targets: list[BodyTarget | None] = [reference()] * 800
    pickup = Follower(s, targets, Reach(gain=0.25))
    pickup.correction[1, 2] = 0.015
    pickup.aim[1, 0] = 0.018
    nominal = Reach(gain=0.42)
    action = place_from(
        pickup, targets, gap_target(2, np.zeros((6, 2)), np.ones(6)), reference=nominal
    )
    assert action.style == nominal
    assert action.correction[1, 2] == 0.015
    assert action.aim[1, 0] == 0.018
