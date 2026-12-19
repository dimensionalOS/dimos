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


"""Offline training utilities for sampled commands and measured responses.

Only the training process needs torch. An episode owns the sample interval,
state representation, command units, and objective.
"""

from __future__ import annotations

from collections.abc import Mapping

import numpy as np
from numpy.typing import NDArray
import torch
from torch import Tensor, nn


def aggregate_episodes(episodes: Mapping[str, str], previous: Mapping[str, str]) -> list[str]:
    """Append newly labeled episodes without renumbering previous windows.

    Keys identify episodes and values identify their labeled contents.
    Replacing labels starts a different dataset. A caller can use the
    returned order to concatenate arbitrary per-episode tensors.
    """
    for name, digest in previous.items():
        if episodes.get(name) != digest:
            raise ValueError(f"Missing or changed episode in continuation: {name}")
    return [*previous, *(name for name in episodes if name not in previous)]


def windows(
    trial: NDArray[np.int64], tick: NDArray[np.int64], horizon: int, stride: int
) -> NDArray[np.int64]:
    """Indices of consecutive samples with no reset or missing observation."""
    start = np.arange(max(0, len(tick) - horizon + 1), dtype=np.int64)
    rows = start[:, None] + np.arange(horizon, dtype=np.int64)
    return np.asarray(
        rows[((trial[rows] == trial[start, None]).all(1)) & (np.diff(tick[rows]) == stride).all(1)],
        dtype=np.int64,
    )


def filter_commands(requests: Tensor, previous: Tensor, retention: float) -> Tensor:
    """Integrate a first-order command filter across an exposure sequence."""
    applied = []
    for requested in requests.unbind(1):
        previous = retention * previous + (1 - retention) * requested
        applied.append(previous)
    return torch.stack(applied, dim=1)


class ResponseModel(nn.Module):
    """Learn a discrete state increment from state and a command with context."""

    def __init__(self, state_dim: int, input_dim: int, width: int = 96) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(state_dim + input_dim, width),
            nn.SiLU(),
            nn.Linear(width, width),
            nn.SiLU(),
            nn.Linear(width, state_dim),
        )

    def forward(self, state: Tensor, inputs: Tensor) -> Tensor:
        increment: Tensor = self.net(torch.cat([state, inputs], -1))
        return state + increment

    def rollout(self, state: Tensor, inputs: Tensor) -> Tensor:
        """Unroll without detaching. Returns the predicted states after each input."""
        states = []
        for u in inputs.unbind(1):
            state = self(state, u)
            states.append(state)
        return torch.stack(states, dim=1)


def fit_response(
    model: ResponseModel,
    states: Tensor,
    inputs: Tensor,
    indices: Tensor,
    *,
    steps: int,
    batch: int,
    seed: int,
) -> None:
    """Supervise a free rollout on logged commands, then freeze only the model."""
    rng = torch.Generator(device=indices.device).manual_seed(seed)
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.002)
    model.train()
    for _ in range(steps):
        window = indices[
            torch.randint(len(indices), (batch,), generator=rng, device=indices.device)
        ]
        pred = model.rollout(states[window[:, 0]], inputs[window[:, :-1]])
        loss = nn.functional.smooth_l1_loss(pred, states[window[:, 1:]], beta=0.1)
        optimizer.zero_grad(set_to_none=True)
        torch.autograd.backward(loss)
        optimizer.step()
    model.eval().requires_grad_(False)
