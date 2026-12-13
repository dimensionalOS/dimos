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

import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from dimos.control.holosoma.policy import KeypointPoses
from dimos.evals.agents.g1_tote import (
    ToteReferenceSegment,
    ToteSubject,
    _lift_wait_ticks,
    _trial_stages,
    recorded_segment_start,
)
from dimos.evals.agents.lib.g1_coordinator import finger_targets
from dimos.evals.environments.g1_tote import ToteEnvironment
from dimos.evals.environments.g1_tracking import sha256
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.unitree.g1.tote_program import ToteCandidate, ToteFeedback


@pytest.fixture
def carry_recording(tmp_path: Path) -> ToteReferenceSegment:
    (tmp_path / "manifest.json").write_text(json.dumps({"plant_sha256": "physical-model"}))
    with SqliteStore(path=tmp_path / "recording.db") as store:
        stream = store.stream("tote", dict, codec="pickle")
        for time, phase, opening in (
            (1.0, "raise", 1.0),
            (4.0, "carry", 0.0),
            (4.02, "release", 1.0),
        ):
            stream.append(
                {
                    "sim_time": time,
                    "phase": phase,
                    "opening": opening,
                    "failure": None,
                    "qpos": [time],
                },
                ts=time,
            )
    return ToteReferenceSegment(
        recording_directory=tmp_path, start_time=4.0, motion=tmp_path / "carry.npz"
    )


def test_recorded_carry_preserves_original_support_and_selected_state(
    carry_recording: ToteReferenceSegment,
) -> None:
    support, state = recorded_segment_start(carry_recording, "physical-model")
    assert support["qpos"] == [1.0]
    assert state["qpos"] == [4.0]


def test_recorded_carry_rejects_changed_physics(carry_recording: ToteReferenceSegment) -> None:
    with pytest.raises(ValueError, match="different physical plant"):
        recorded_segment_start(carry_recording, "other-model")


def test_recorded_carry_rejects_unrecorded_start(carry_recording: ToteReferenceSegment) -> None:
    segment = carry_recording.model_copy(update={"start_time": 5.0})
    with pytest.raises(ValueError, match="outside the recorded samples"):
        recorded_segment_start(segment, "physical-model")


def test_recorded_carry_rejects_released_grasp(carry_recording: ToteReferenceSegment) -> None:
    segment = carry_recording.model_copy(update={"start_time": 4.02})
    with pytest.raises(ValueError, match="closed-gripper carry"):
        recorded_segment_start(segment, "physical-model")


def test_missing_generated_motion_is_rejected_before_start(
    carry_recording: ToteReferenceSegment,
) -> None:
    candidate = carry_recording.recording_directory / "candidate.json"
    candidate.write_text("{}")
    subject = ToteSubject(candidate=candidate, reference_segment=carry_recording)
    with pytest.raises(ValueError, match="motion is missing"):
        subject.preflight(ToteEnvironment())


@pytest.mark.parametrize("corrupt_parent", [False, True])
def test_chained_carry_retains_original_support_calibration(
    carry_recording: ToteReferenceSegment,
    corrupt_parent: bool,
) -> None:
    parent = carry_recording.recording_directory
    child = parent / "continuation"
    child.mkdir()
    with SqliteStore(path=child / "recording.db") as store:
        stream = store.stream("tote", dict, codec="pickle")
        stream.append({"sim_time": 1.0, "qpos": [999.0]}, ts=1.0)
        stream.append(
            {
                "sim_time": 4.0,
                "qpos": [123.0],
                "phase": "carry_reference",
                "opening": 0.0,
                "failure": None,
            },
            ts=4.0,
        )
    (child / "manifest.json").write_text(
        json.dumps(
            {
                "plant_sha256": "physical-model",
                "reference_segment": carry_recording.model_dump(mode="json"),
                "source_manifest_sha256": sha256(parent / "manifest.json"),
                "source_recording_sha256": sha256(parent / "recording.db"),
            }
        )
    )
    segment = carry_recording.model_copy(update={"recording_directory": child})
    if corrupt_parent:
        (parent / "manifest.json").write_text("{}")
        with pytest.raises(ValueError, match="parent evidence changed"):
            recorded_segment_start(segment, "physical-model")
    else:
        support, state = recorded_segment_start(segment, "physical-model")
        assert support["qpos"] == [1.0]
        assert state["qpos"] == [123.0]


def test_gripper_outputs_keep_independent_joint_positions_in_metres() -> None:
    left = JointState(name=["left_dex1/finger_1"], position=[-0.013])
    right = JointState(name=["right_dex1/finger_1"], position=[0.019])
    assert finger_targets({"left": [left], "right": [right]}) == pytest.approx(
        {"left_dex1/finger_1/position": -0.013, "right_dex1/finger_1/position": 0.019}
    )


@pytest.mark.parametrize("count", [0, 2])
def test_one_missing_or_duplicate_hand_command_invalidates_the_pair(count: int) -> None:
    left = JointState(name=["left_dex1/finger_1"], position=[0.0])
    right = JointState(name=["right_dex1/finger_1"], position=[0.0])
    with pytest.raises(ValueError, match="one right gripper"):
        finger_targets({"left": [left], "right": [right] * count})


def test_swapped_grippers_cannot_drive_the_wrong_hand() -> None:
    left = JointState(name=["left_dex1/finger_1"], position=[0.0])
    right = JointState(name=["right_dex1/finger_1"], position=[0.0])
    with pytest.raises(ValueError, match="left_dex1"):
        finger_targets({"left": [right], "right": [left]})


def test_surveyed_trial_observes_the_same_placement_goal_as_the_live_action() -> None:
    initial = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    source = KeypointPoses(np.array([[-0.47, 0.075, 0.729]]), np.array([[1.0, 0, 0, 0]]))
    destination = [-0.47, -0.065, 0.729]
    settings: dict[str, Any] = {
        "table_fixture": {
            "table_m": [1.50, 0.90, 0.729],
            "rim_envelope_m": [0.30, 0.20, 0.15],
            "pickup_m": [0.46, 0.0],
            "yaw_rad": 0.01,
            "clear_interval_m": [-0.16, 0.05],
            "review": "Front strip checked",
            "video_sha256": "a" * 64,
            "survey_sha256": "b" * 64,
            "scale_sensitivity": 0.01,
            "landmark_sensitivity_m": 0.004,
            "fit_error_m": 0.002,
        },
        "destination_position": destination,
    }
    candidate = ToteCandidate(feedback=ToteFeedback())
    stages = {s.name: s for s in _trial_stages(candidate, initial, source, settings)}
    place = stages["place"]
    hover = stages["carry"]
    assert place.object_goal is not None
    assert hover.object_goal is not None
    np.testing.assert_allclose(place.object_goal.positions[0], destination)
    np.testing.assert_allclose(hover.object_goal.positions[0], [-0.47, -0.065, 0.814])
    np.testing.assert_allclose(
        place.target.positions[2] - stages["lift"].target.positions[2], [0, -0.07, 0]
    )
    with pytest.raises(ValueError, match="reviewed strip"):
        _trial_stages(
            candidate, initial, source, {**settings, "destination_quaternion": [1, 0, 0, 0]}
        )

    # The nominal start just clears this box. A settled pickup 2 cm
    # farther back no longer clears it along the same planned move.
    measured = {
        **dict(settings["table_fixture"]),
        "obstacles": [
            {"landmark": "tin", "offset_m": [-0.29, -0.35], "size_m": [0.18, 0.12, 0.12]}
        ],
    }
    settings = {**settings, "table_fixture": measured}
    _trial_stages(candidate, initial, source, settings)
    moved = KeypointPoses(source.positions - [0.02, 0, 0], source.orientations)
    with pytest.raises(ValueError, match="blocked by tin"):
        _trial_stages(candidate, initial, moved, settings)


def test_operator_wait_is_a_timed_part_of_the_surveyed_trial() -> None:
    assert _lift_wait_ticks({}) == 0
    settings = {"table_fixture": {}, "maximum_simulated_seconds_per_trial": 125}
    assert _lift_wait_ticks({**settings, "lift_choice_wait_s": 62.5}) == 3125
    with pytest.raises(ValueError, match="measured table"):
        _lift_wait_ticks({"lift_choice_wait_s": 1})
    for invalid in (-0.1, 0.015, 125, float("inf"), "60", True):
        with pytest.raises(ValueError, match="lift choice"):
            _lift_wait_ticks({**settings, "lift_choice_wait_s": invalid})
