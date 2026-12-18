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

pytest.importorskip("mujoco")
import mujoco

from dimos.evals.environments.lib.placement import (
    PlacementLimits,
    PlacementObserver,
    PlacementSample,
    placement_failure,
    settled_placement,
)
from dimos.evals.types import Outcome
from dimos.memory.store.sqlite import SqliteStore


@pytest.fixture
def limits():
    return PlacementLimits(position=(0, 0, 0.2), tolerance=(0.002, 0.002, 0.002))


@pytest.fixture
def settled():
    return [
        PlacementSample(t, (0, 0, 0.2), (1, 0, 0, 0), 0, 0, 9.81, False)
        for t in np.arange(26) * 0.02
    ]


@pytest.mark.parametrize(
    "changes,reason",
    [
        ({"robot_contact": True}, "object still contacts robot"),
        ({"support_force": 0}, "object lacks support force"),
        ({"linear_speed": 0.02}, "object has not settled"),
        ({"angular_speed": 0.1}, "object has not settled"),
        ({"relative_position": (0.003, 0, 0.2)}, "object outside placement tolerance"),
        ({"relative_position": (0, 0, 0.21)}, "object outside placement tolerance"),
        ({"relative_quaternion": (0, 1, 0, 0)}, "object orientation outside placement tolerance"),
        ({"support_force": float("nan")}, "invalid placement observation"),
        ({"relative_quaternion": (0, 0, 0, 0)}, "invalid placement observation"),
    ],
)
def test_one_bad_sample_cannot_be_hidden_by_a_successful_final_pose(
    settled, limits, changes, reason
):
    settled[10] = replace(settled[10], **changes)
    assert placement_failure(settled, limits) == reason


def test_settling_requires_contiguous_advancing_simulation_time(settled, limits):
    assert placement_failure(settled, limits) is None
    assert placement_failure(settled[1:], limits) == "incomplete settling interval"
    assert placement_failure(settled[:10] + settled[13:], limits) == "gap in settling observations"
    assert placement_failure([*settled, settled[-1]], limits) == "nonmonotonic placement clock"
    assert placement_failure([*settled, settled[0]], limits) == "nonmonotonic placement clock"


def test_new_complete_settling_interval_can_follow_robot_release(settled, limits):
    initial = replace(settled[0], time=-0.02, robot_contact=True)
    assert placement_failure([initial, *settled], limits) is None


@pytest.mark.parametrize("held,score", [(True, 0.0), (False, 1.0)])
def test_eval_grader_reads_release_and_support_evidence_from_mem2(
    tmp_path, mocker, settled, limits, held, score
):
    path = tmp_path / "recording.db"
    with SqliteStore(path=path) as store:
        stream = store.stream("placement", PlacementSample, codec="pickle")
        for sample in settled:
            stream.append(replace(sample, robot_contact=held), ts=sample.time)
    outcome = Outcome(trajectory=mocker.Mock(), artifacts={"recording": path})
    assert settled_placement(limits)(outcome) == score


@pytest.mark.parametrize("object_first", [False, True])
@pytest.mark.parametrize("finger_x", [0.119, 0.121])
def test_actual_support_force_and_robot_release_include_margin_contacts(object_first, finger_x):
    object_xml = '<body name="object" pos="0 0 .201"><freejoint/><geom type="box" size=".1 .1 .1" mass="1"/></body>'
    base_xml = '<body name="base"><geom type="box" size=".2 .2 .1"/></body>'
    bodies = object_xml + base_xml if object_first else base_xml + object_xml
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option timestep=".002"/><worldbody>'
        + bodies
        + '<body name="robot" mocap="true" pos="1 0 0">'
        '<body name="finger"><geom type="box" size=".02 .02 .02" margin=".002"/></body>'
        "</body></worldbody></mujoco>"
    )
    data = mujoco.MjData(model)
    observer = PlacementObserver(
        model, object_body="object", support_body="base", robot_roots=["robot"]
    )
    mujoco.mj_step(model, data, nstep=500)
    mujoco.mj_forward(model, data)
    sample = observer.sample(data)
    assert sample.support_force == pytest.approx(9.81, abs=1e-4)
    assert sample.linear_speed < 1e-6
    assert not sample.robot_contact
    # A descendant finger touching the already-supported object must reject release.
    data.mocap_pos[0] = [finger_x, 0, 0.2]
    mujoco.mj_forward(model, data)
    assert observer.sample(data).robot_contact


def test_unknown_or_overlapping_robot_ownership_cannot_claim_release():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="object"><freejoint/><geom size=".1"/></body>'
        "</worldbody></mujoco>"
    )
    with pytest.raises(ValueError, match="Declare robot"):
        PlacementObserver(model, object_body="object", support_body="world", robot_roots=[])
    with pytest.raises(ValueError, match="disjoint"):
        PlacementObserver(model, object_body="object", support_body="world", robot_roots=["object"])


@pytest.mark.parametrize(
    "changes",
    [
        {"dwell": 0},
        {"max_gap": float("nan")},
        {"tolerance": (-1, 1, 1)},
        {"quaternion": (0, 0, 0, 0)},
    ],
)
def test_invalid_acceptance_thresholds_are_rejected(limits, changes):
    with pytest.raises(ValueError):
        replace(limits, **changes)
