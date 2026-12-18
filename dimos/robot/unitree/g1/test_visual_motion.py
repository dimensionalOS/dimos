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


"""Motion observations, paired model deployment and SONIC reference effects."""

from pathlib import Path
from unittest.mock import Mock

import numpy as np
import onnxruntime as ort
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

from dimos.autoresearch.artifact import digest
from dimos.robot.unitree.g1.carry import GRIP_PIVOT_M
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing_control import PickupGuidance
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy, PickupRequest, PickupResponse
from dimos.robot.unitree.g1.visual_motion import (
    PHASES,
    MotionObservation,
    MotionUpdate,
    context,
    steer,
)


@pytest.mark.parametrize("hand", [0, 1])
def test_wrist_rotation_preserves_pinch_and_moves_only_active_hand(hand: int) -> None:
    wrists = np.zeros((2, 3))
    turns = np.tile([1.0, 0.0, 0.0, 0.0], (2, 1))
    frame = Rotation.from_euler("z", 90, degrees=True)
    steer(wrists, turns, hand, frame, np.array([0.01, 0.0, 0.04, 0.2, -0.03, 0.0, 0.0]))
    turn = Rotation.from_quat(turns[hand], scalar_first=True)
    np.testing.assert_allclose(
        wrists[hand] + turn.apply([GRIP_PIVOT_M, 0.0, 0.0]), [GRIP_PIVOT_M, 0.01, 0.04]
    )
    np.testing.assert_allclose(turn.as_rotvec(), [0.03, 0.2, 0.0])
    np.testing.assert_array_equal(wrists[1 - hand], np.zeros(3))
    np.testing.assert_array_equal(turns[1 - hand], [1.0, 0.0, 0.0, 0.0])


@pytest.mark.parametrize("hand", [0, 1])
def test_policy_streams_active_camera_across_grasp_and_transfer(
    tmp_path: Path, mocker: MockerFixture, hand: int
) -> None:
    network = tmp_path / "actor.onnx"
    network.write_bytes(b"test actor")
    head, eye, actor = Mock(), Mock(), Mock()
    eye.run.return_value = [np.array([[1.0, 0.0]])]
    actor.run.return_value = [np.arange(7, dtype=np.float32)[None]]
    mocker.patch.object(ort, "InferenceSession", side_effect=[head, eye, actor])
    policy = PickupPolicy(
        network,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
        (400, 400, 320, 240),
        wrist_onnx=network,
        motion_onnx=network,
    )
    poses = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    goal = SparseReference("five_point", poses.positions[None], poses.orientations[None])
    dark = np.zeros((60, 80, 3), dtype=np.uint8)
    policy.wrist(dark, 1.0, 1 - hand)
    for i, phase in enumerate(PHASES):
        state = np.array([i, hand], dtype=np.float32)
        observation = MotionObservation(digest(network), "same", phase, state)
        request = PickupRequest(
            "first",
            0.5,
            0.9,
            1.8,
            0.1,
            phase == "close",
            poses,
            goal,
            0.8,
            hand=hand,
            placing=phase == "set",
            motion=observation,
        )
        policy.wrist(dark + 255, 1.0 + 0.2 * i, hand)
        response = policy.infer(request)
        assert response is not None and response.motion is not None
        np.testing.assert_allclose(response.motion.action, np.arange(7))
        inputs = actor.run.call_args.args[1]
        assert set(inputs) == {"depth", "history"}
        np.testing.assert_allclose(inputs["depth"], 1.0)
        np.testing.assert_array_equal(
            inputs["history"][0, :, 0], np.maximum(0, np.arange(i - 2, i + 1))
        )
        assert policy.infer(request) is None
        policy.wrist(dark, 1.04 + 0.2 * i, hand)
        policy.infer(request)
    assert actor.run.call_count == len(PHASES)
    policy.wrist(dark, 5.0, hand)
    observation = MotionObservation(
        digest(network), "next", "over", np.array([3, 5], dtype=np.float32)
    )
    policy.infer(
        PickupRequest(
            "next", 0.5, 0.9, 1.8, 0.1, False, poses, goal, 0.8, hand=hand, motion=observation
        )
    )
    np.testing.assert_array_equal(
        actor.run.call_args.args[1]["history"][0], np.tile([3.0, 5.0], (3, 1))
    )
    np.testing.assert_allclose(actor.run.call_args.args[1]["depth"], -1.0)


def test_motion_state_does_not_depend_on_map_translation() -> None:
    points = np.arange(15, dtype=float).reshape(5, 3) / 100
    original = context("move", 0, *points)
    np.testing.assert_allclose(
        context("move", 0, *(points + np.array([0.6, 0.8, 0.2]))), original, atol=1e-6
    )
    assert not np.array_equal(context("set", 0, *points), original)


def test_grasp_updates_do_not_erase_continuous_guidance() -> None:
    guidance = PickupGuidance(lambda _: None)
    guidance.begin_attempt("over", 1.0)
    motion = MotionUpdate(1.0, np.ones(7))
    response = PickupResponse("over", 0, (0.01, 0.02), 0.3, 0.4, motion)
    guidance.receive(response)
    assert guidance.motion is motion
    np.testing.assert_array_equal(guidance.command.xy, [0.0, 0.0])
    guidance.reset("lower", 0.8)
    guidance.receive(PickupResponse("lower", 1, (0.02, 0.03), 0.9, 0.8))
    assert guidance.motion is motion
    np.testing.assert_allclose(guidance.command.xy, [0.02, 0.03])
    guidance.begin_attempt("over2", 1.0)
    guidance.receive(response)
    assert guidance.motion is None
