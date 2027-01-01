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

import os

import numpy as np
import pytest

from dimos.control.policy_tracker import PolicyTrackerConfig, load_actor
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.robot.manipulators.openyam.config import (
    OPENYAM_HOME_JOINTS,
    OPENYAM_POLICY_MODEL_SHA256,
    OPENYAM_POLICY_MODEL_URI,
    OPENYAM_POLICY_TCP,
    make_openyam_model_config,
)


def _fk(robot=None):
    model = make_openyam_model_config(robot=robot)
    return PinocchioFK(
        model.model, model.joint_names, model.base_link, (OPENYAM_POLICY_TCP, "gripper_tip")
    )


@pytest.mark.parametrize("robot", [None, "arm"])
def test_urdf_fk_preserves_policy_tcp(robot):
    # Frozen browser-plant poses from before replacing the custom chain.
    cases = [
        ((0.0,) * 6, (0.2402969, 0.000002, 0.1009017, 1.0, 0.0, 0.0, 0.0)),
        (
            OPENYAM_HOME_JOINTS,
            (
                0.3722517363367851,
                4.616852332123585e-06,
                0.3295063253566963,
                0.9999999999995002,
                4.998289253351354e-07,
                7.828450228991282e-12,
                8.65926611233702e-07,
            ),
        ),
        (
            (0.32, -0.68, 0.93, -0.19, 0.47, -0.55),
            (
                -0.18678343940036393,
                -0.14076323545199068,
                0.33622011626148757,
                0.7959270087459739,
                0.03606007102186949,
                -0.5636041331617755,
                -0.21806019606876353,
            ),
        ),
        (
            (-0.8, 0.45, 0.27, 0.7, -0.35, 0.4),
            (
                0.20301907402678226,
                -0.127676095124007,
                0.284822804330893,
                0.9510299580536092,
                0.05013167120934952,
                -0.2542728684159849,
                -0.1684462609077904,
            ),
        ),
    ]
    fk = _fk(robot)
    for q, expected in cases:
        for frame in (OPENYAM_POLICY_TCP, "gripper_tip"):
            np.testing.assert_allclose(fk.xyz_wxyz(q, frame), expected, rtol=0, atol=1e-12)


@pytest.mark.self_hosted
def test_n53_20k_load_and_infer():
    fk = _fk()
    config = PolicyTrackerConfig(
        dof=6,
        history_len=16,
        period=0.020,
        joint_bounds=((-2.0, 2.0),) * 6,
        fk=lambda q: fk.xyz_wxyz(q, OPENYAM_POLICY_TCP),
        model_uri=os.environ.get("OPENYAM_N53_TEST_MODEL", OPENYAM_POLICY_MODEL_URI),
        expected_sha256=OPENYAM_POLICY_MODEL_SHA256,
    )
    actor = load_actor(config)  # Also checks the exact input and output names, shape and dtype.
    q = tuple(OPENYAM_HOME_JOINTS)
    history = np.tile((*q, *(0.0,) * 6, *q, 0.0), (16, 1))
    history[-1, -1] = 1.0
    obs = np.asarray([(*history.ravel(), *config.fk(q), *q, 2.0)], dtype=np.float32)
    output = actor(obs)
    assert output.shape == (1, 6)
    assert output.dtype == np.float32
    assert np.isfinite(output).all()
    assert np.max(np.abs(output - np.asarray(q))) < 0.2
