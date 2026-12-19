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


"""A residual may only change the action channels accepted by the current skill."""

import pytest
import torch
from torch import Tensor, nn

pytest.importorskip("supervisualmimic.models")
from train_release import Recovery, balanced


class UnitCommand(nn.Module):
    def forward(self, depth: Tensor, history: Tensor) -> Tensor:
        return depth[:, 0, :7]


def test_pickup_and_torso_are_frozen_on_both_hands() -> None:
    actor = Recovery(UnitCommand(), 0.5)
    history = torch.zeros(18, 3, 25)
    history[:, -1, :9] = torch.eye(9).repeat(2, 1)
    history[:9, -1, 9] = -1
    history[9:, -1, 9] = 1
    output = actor(torch.ones(18, 1, 7), history)
    expected = torch.zeros(9, 7)
    expected[4:, :3] = 0.5
    expected[4:7, 3:5] = 0.5
    expected[6:8, 6] = 0.5
    torch.testing.assert_close(output, expected.repeat(2, 1))


def test_balancing_keeps_intact_sequences_across_phase_changes() -> None:
    data = {
        "trial": torch.tensor([0] * 7 + [1] * 5),
        "tick": 10 * torch.arange(12),
        "miss": torch.arange(12) >= 7,
    }
    pool = balanced(data)
    assert len(pool) == 6
    assert data["miss"][pool[:, 0]].sum() == 3
    assert (data["trial"][pool] == data["trial"][pool[:, :1]]).all()
    assert (torch.diff(data["tick"][pool]) == 10).all()
