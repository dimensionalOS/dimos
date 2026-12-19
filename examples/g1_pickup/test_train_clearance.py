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

"""The exported correction has authority only over the selected channels."""

from pathlib import Path

import numpy as np
import pytest
import torch
from torch import Tensor, nn

pytest.importorskip("supervisualmimic.models")
from train_clearance import Residual, balanced, dataset


def test_residual_uses_measured_context_and_only_changes_enabled_channels() -> None:
    class Command(nn.Module):
        def forward(self, image: Tensor, history: Tensor) -> Tensor:
            return image[:, 0, :7]

    route = nn.Linear(7, 1, bias=False)
    with torch.no_grad():
        route.weight.zero_()
        route.weight[0, 0] = 1.0
    actor = Residual(Command(), Command(), route, 0.5)
    history = torch.zeros(4, 3, 25)
    history[:, -1, 9] = torch.tensor([-1.0, 1.0, 1.0, 1.0])
    history[torch.arange(4), -1, [6, 6, 7, 8]] = 1.0
    result = actor(torch.ones(4, 1, 7), history)
    torch.testing.assert_close(
        result,
        torch.tensor(
            [
                [1.0] * 7,
                [1.5, 1.5, 1.5, 1.5, 1.5, 1.0, 1.5],
                [1.5, 1.5, 1.5, 1.0, 1.0, 1.0, 1.5],
                [1.5, 1.5, 1.5, 1.0, 1.0, 1.0, 1.0],
            ]
        ),
    )


def test_balancing_never_crosses_attempts_or_reset_boundaries(tmp_path: Path) -> None:
    inputs = []
    for i, hand in enumerate([0, 1]):
        p = tmp_path / f"{i}.npz"
        count = 9 + i
        shape = (count, 1)
        np.savez(
            p,
            history=np.zeros(shape),
            image=np.zeros(shape),
            privileged=np.zeros(shape),
            target=np.zeros(shape),
            hand=np.full(count, hand),
            phase=np.full(count, "release"),
            late=np.ones(count, dtype=bool),
            tick=10 * np.arange(count),
            attempt=np.array([0] * 3 + [1] * (count - 3)),
        )
        inputs.append(p)
    rows = dataset(inputs)
    ix = balanced(rows).numpy()
    np.testing.assert_array_equal(rows["hand"][ix[:, 0]], [0, 0, 0, 1, 1, 1])
    assert np.all(rows["attempt"][ix] == rows["attempt"][ix[:, :1]])
