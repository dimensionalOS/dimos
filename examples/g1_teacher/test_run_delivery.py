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

"""The motion source advances from live feedback at the controller boundary."""

from __future__ import annotations

from dataclasses import replace

from delivery_motion import Follower, Reach, Segment, View
import numpy as np
from run_delivery import follow
from test_delivery_motion import pick, reference

from dimos.robot.unitree.g1.body_reference import BodyTarget


def test_repeated_reference_reobserves_the_object_and_retains_idle_ticks() -> None:
    nominal = reference()
    targets: list[BodyTarget | None] = [nominal] * 800
    targets[99] = None
    full = pick()
    s = replace(full, start=99, stop=101, grips=full.grips[99:101], placed=full.placed[99:101])
    feedback = np.zeros((2, 3))
    observed = []

    def observe(segment: Segment) -> View:
        observed.append(segment.index)
        return View(np.eye(3), feedback, np.zeros(3), np.eye(3))

    # Use the complete recorded gesture for the policy, and request just the
    # last idle tick and the first tick of descent twice.
    policy = Follower(full, [nominal] * 800, Reach())
    for offset in (0.02, -0.05):
        output = follow(targets, s, policy, observe)
        assert next(output) == (99, None)
        feedback[1, 0] = offset
        tick, command = next(output)
        assert tick == 100
        assert command is not None and command.wrists is not None
        assert offset * command.wrists[1, 0] < 0
        assert list(output) == []
    assert observed == [0, 0]
    np.testing.assert_array_equal(nominal.wrists, np.zeros((2, 3)))
