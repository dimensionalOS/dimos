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

"""A signed position-error problem with exact motor lag and unknown plant gain."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import torch
from torch import Tensor

pytest.importorskip("supermimic.learners.policy_learner")
from privileged import fit, load_dynamics, windows
from privileged_actor import PrivilegedActor


def test_replay_does_not_invent_transitions_between_episodes() -> None:
    data = np.array([[[0], [1], [2]], [[6], [7], [8]]], dtype=np.float32)
    assert windows(data, 2).squeeze(-1).tolist() == [[0, 1], [1, 2], [6, 7], [7, 8]]


def filter_command(x: Tensor, action: Tensor, prediction: Tensor) -> Tensor:
    return torch.cat((prediction[:, :1], 0.4 * x[:, 1:] + 0.6 * action), dim=1)


def reward(x: Tensor, action: Tensor) -> Tensor:
    return -x[:, 0].square() - 0.01 * action[:, 0].square()


def test_bptt_learns_opposite_corrections_without_demonstrations(tmp_path: Path) -> None:
    rng = np.random.default_rng(945)
    initial = rng.uniform(-1, 1, (40, 1, 1)).astype(np.float32)
    actions = rng.uniform(-1, 1, (40, 9, 1)).astype(np.float32)
    motor = np.zeros((40, 10, 1), dtype=np.float32)
    for i in range(9):
        motor[:, i + 1] = 0.4 * motor[:, i] + 0.6 * actions[:, i]
    position = initial + 0.4 * np.cumsum(motor, axis=1)
    states = np.concatenate((position, motor), axis=-1)

    with torch.random.fork_rng(devices=[]):
        result = fit(
            states[:32],
            actions[:32],
            reward,
            valid_states=states[32:],
            valid_actions=actions[32:],
            transition=filter_command,
            model_steps=100,
            actor_steps=70,
            batch_size=32,
            horizon=4,
            seed=64,
        )
    result.save(tmp_path)
    model = load_dynamics(tmp_path / "dynamics.pt", transition=filter_command)
    predicted = model.predict(states[32:, 0], actions[32:, :4])
    np.testing.assert_allclose(predicted[:, :, 1], motor[32:, 1:5, 0], atol=1e-6)
    assert result.report["rmse_by_step"][-1] < result.report["persistence_by_step"][-1]

    actor = PrivilegedActor.load(tmp_path / "actor.npz")
    x = np.array([[-0.8, 0.0], [0.8, 0.0]], dtype=np.float32)
    with torch.no_grad():
        raw = result.actor({"actor": torch.from_numpy(x)})
    np.testing.assert_allclose(actor(x), raw.numpy(), atol=1e-6)
    np.testing.assert_allclose(actor(x[0]), actor(x)[0], atol=1e-6)
    for _ in range(4):
        x[:, 1:] = 0.4 * x[:, 1:] + 0.6 * actor(x)
        x[:, :1] += 0.4 * x[:, 1:]
    assert (np.abs(x[:, 0]) < 0.4).all()
