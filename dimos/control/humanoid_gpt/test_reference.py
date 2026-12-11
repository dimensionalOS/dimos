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

import numpy as np
import pinocchio as pin
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.humanoid_gpt.constants import DEFAULT_QPOS
from dimos.control.humanoid_gpt.motion import prepare_clip
from dimos.control.humanoid_gpt.reference import BODY_JOINTS, BodyRetargeter, WristRetargeter
from dimos.teleop.webxr.body_tracking import BodyJointPose, BodyTrackingSnapshot


def body(delta=0.0):
    positions = [
        [-0.25, 1.2, -0.3],
        [0.25, 1.2, -0.3],
        [-0.1, 0.05, -delta],
        [0.1, 0.05, 0],
        [0, 1.4, 0],
        [0, 1, 0],
    ]
    return BodyTrackingSnapshot(
        type="body_tracking_snapshot",
        capture_time_s=1.0,
        frame_id="local-floor",
        joints={
            name: BodyJointPose(position=tuple(p), orientation=(0.0, 0.0, 0.0, 1.0))
            for name, p in zip((*BODY_JOINTS, "hips"), positions, strict=True)
        },
    )


def test_continuous_wrist_ik_moves_requested_hand_without_clutch_or_leg_motion():
    retargeter = WristRetargeter()
    poses = retargeter.calibrate(DEFAULT_QPOS[7:])
    rotations = Rotation.from_quat(poses[:, 3:]).as_quat(scalar_first=True)
    baseline = retargeter.solve(poses[:, :3], rotations)
    np.testing.assert_allclose(baseline, DEFAULT_QPOS[7:], atol=1e-6)
    poses[0, 0] += 0.05
    for _ in range(50):
        target = retargeter.solve(poses[:, :3], rotations)
    np.testing.assert_array_equal(target[:15], DEFAULT_QPOS[7:22])
    np.testing.assert_array_equal(target[22:], DEFAULT_QPOS[29:])
    assert np.linalg.norm(target[15:22] - baseline[15:22]) > 0.1
    assert retargeter.error < 0.01


def test_body_ik_tracks_a_foot_and_requires_real_leg_input():
    retargeter = BodyRetargeter()
    retargeter.calibrate(body(), DEFAULT_QPOS)
    np.testing.assert_allclose(retargeter.solve(body()), DEFAULT_QPOS, atol=1e-6)
    for _ in range(30):
        result = retargeter.solve(body(0.03))
    assert np.linalg.norm(result[7:13] - DEFAULT_QPOS[7:13]) > 0.02
    pin.framesForwardKinematics(retargeter.model, retargeter.data, retargeter.q)
    foot_delta = (
        retargeter.data.oMf[retargeter.frames[2]].translation
        - retargeter.initial_robot[2].translation
    )
    assert foot_delta[0] > 0.015  # WebXR -Z is robot forward, not robot up
    assert abs(foot_delta[2]) < 0.01
    missing = body().model_copy(update={"joints": {}})
    with pytest.raises(ValueError, match="ankles"):
        retargeter.calibrate(missing, DEFAULT_QPOS)


def test_clip_smoothing_handles_quaternion_sign_and_aligns_heading():
    clip = np.repeat(DEFAULT_QPOS[None], 3, axis=0)
    clip[:, 0] = [5, 6, 7]
    clip[1, 3:7] *= -1
    quat = Rotation.from_euler("z", 90, degrees=True).as_quat(scalar_first=True)
    result = prepare_clip(clip, quat)
    np.testing.assert_allclose(result[:, :2], [[0, 0], [0, 0.2], [0, 0.56]], atol=1e-6)
    np.testing.assert_allclose(result[:, 3:7], np.repeat(quat[None], 3, axis=0), atol=1e-6)
