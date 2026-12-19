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

"""Final delivery is scored from solver data, independently of action receipts."""

from delivery import delivery
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from station import packing_routine, packing_steps

from dimos.evals.environments.lib.packing_score import _Force
from dimos.manipulation.grasping.tote import TransferRoles
from dimos.manipulation.surfaces import WorkSurface
from dimos.robot.unitree.g1.packing import PackingSite


@pytest.fixture
def site() -> PackingSite:
    return PackingSite(
        source=WorkSurface("A", (-1, -0.5), (-1, 1), 0.7, ("+x",)),
        destination=WorkSurface("B", (0.5, 1), (-1, 1), 0.8, ("-x",)),
        roles=TransferRoles(
            item="tote", item_name="Blue tote", source="A", source_name="Source", destination="B"
        ),
        tote_m=(0.3, 0.2, 0.12),
        mark_xy_m=(0, 0),
        goal_xy_m=(0.75, 0),
        scene_sha256="0" * 64,
        survey_sha256="1" * 64,
    )


def test_delivery_measures_rotated_contents_and_uninterrupted_support(site: PackingSite) -> None:
    poses = np.zeros((4, 7, 7))
    poses[:, :, :3] = [0.75, 0.0, 0.8]
    poses[:, 0, 3:] = Rotation.from_euler("z", 90, degrees=True).as_quat(scalar_first=True)
    poses[:, 1:, 3:] = Rotation.from_euler("x", 35, degrees=True).as_quat(scalar_first=True)
    poses[:, 1:, 1] = [-0.11, 0, 0.11] * 2
    poses[:, 1:, 0] += [-0.04] * 3 + [0.04] * 3
    forces = np.zeros((4, int(_Force.COUNT)))
    forces[:, _Force.TOTE_DESTINATION] = [10, 0, 10, 10]
    forces[2, _Force.ROBOT_LOAD] = 4
    outcome = delivery(site, poses, forces, 0.002)
    assert outcome["delivered"]
    assert outcome["continuous_s"] == pytest.approx(0.002)
    held = delivery(site, poses[:3], forces[:3], 0.002)
    assert held["arrived"] and not held["delivered"]
    assert outcome["bottles_retained"] == 6

    poses[-1, 3, 0] += 0.2
    missing = delivery(site, poses, forces, 0.002)
    assert not missing["delivered"]
    assert missing["bottles_retained"] == 5
    assert missing["continuous_s"] == 0


def test_tote_needs_receiving_desk_contact_and_six_bases_below_rim(site: PackingSite) -> None:
    poses = np.zeros((1, 7, 7))
    poses[:, :, :4] = [0.75, 0, 0.8, 1]
    forces = np.zeros((1, int(_Force.COUNT)))
    forces[:, _Force.TOTE_SOURCE] = 10
    unsupported = delivery(site, poses, forces, 0.002)
    assert not unsupported["delivered"]
    assert not unsupported["destination_supported"]

    forces[:, _Force.TOTE_DESTINATION] = 10
    poses[0, 1, 2] += 0.15
    overhead = delivery(site, poses, forces, 0.002)
    assert not overhead["delivered"]
    assert overhead["bottles_retained"] == 5


def test_six_loose_bottles_then_transfer() -> None:
    actions = packing_steps("bin", "desk", 6, delivery=True)
    assert [(a.verb, a.target) for a in actions] == [("pick", "bottle"), ("place", "bin")] * 6 + [
        ("pick", "bin"),
        ("carry", "desk"),
        ("place", "desk"),
    ]


def test_empty_start_loading_and_delivery_are_scored_separately(site: PackingSite) -> None:
    poses = np.zeros((5, 7, 7))
    poses[:, :, :4] = [-0.75, 0, 0.7, 1]
    poses[0, 1:, 1] = 0.3
    poses[1, 6, 1] = 0.3
    poses[4, :, 0] = 0.75
    forces = np.zeros((5, int(_Force.COUNT)))
    forces[:4, _Force.TOTE_SOURCE] = 10
    forces[1:, _Force.BOTTOM : _Force.OTHER_BODY] = 1
    forces[2, _Force.ROBOT_LOAD] = 1
    forces[3, _Force.BOTTOM] = 0
    forces[4, _Force.TOTE_DESTINATION] = 10
    held = delivery(site, poses[:3], forces[:3], 0.002)
    assert held["source_released_peak"] == 5
    assert not held["delivered"]
    loose = delivery(site, poses, forces, 0.002)
    assert loose["source_released_peak"] == 6
    assert loose["source_floor_peak"] == 5
    assert loose["empty_start_delivered"]
    staged = delivery(site, poses[1:], forces[1:], 0.002)
    assert staged["delivered"] and not staged["empty_start_delivered"]


def test_observed_routine_repeats_until_provider_reports_loaded() -> None:
    routine = packing_routine("bin", "destination", None, delivery=True)
    assert routine.repeat is not None
    assert (routine.repeat.through, routine.repeat.while_state) == (2, "ready")
    assert [(a.verb, a.target) for a in routine.steps] == [
        ("pick", "bottle"),
        ("place", "bin"),
        ("pick", "bin"),
        ("carry", "destination"),
        ("place", "destination"),
    ]
    fixed = packing_routine("bin", "destination", 2, delivery=True)
    assert fixed.repeat is None
    assert len(fixed.steps) == 7
