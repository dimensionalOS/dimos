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
import pytest
import torch

from dimos.autoresearch.sequence import (
    ResponseModel,
    aggregate_episodes,
    filter_commands,
    fit_response,
    windows,
)


def test_windows_respect_trials_and_every_interval() -> None:
    trial = np.array([3, 3, 3, 4, 4, 4, 4, 4, 4])
    ticks = np.array([0, 2, 4, 6, 8, 11, 12, 14, 16])
    np.testing.assert_array_equal(windows(trial, ticks, 3, 2), [[0, 1, 2], [6, 7, 8]])
    assert windows(trial[:1], ticks[:1], 3, 2).shape == (0, 3)


def test_filtered_sequence_matches_control_clock() -> None:
    u = torch.tensor([[[1.0, -0.7], [0.2, 0.5], [-0.2, 0.0]]])
    x = torch.zeros_like(u[:, 0])
    actual = filter_commands(u, x, 0.8**10)
    for i, row in enumerate(u.unbind(1)):
        for _ in range(10):
            x = x + (row - x) / 5.0
        torch.testing.assert_close(actual[:, i], x)


def test_learned_response_backpropagates_through_multiple_commands() -> None:
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(3)
        commands = torch.randn(128, 1)
        state = commands.cumsum(0) - commands
        net = ResponseModel(1, 1, width=24)
        ix = torch.arange(128).unfold(0, 4, 1)
        fit_response(net, state, commands, ix, steps=300, batch=32, seed=5)
        u = commands[ix[:, :-1]].requires_grad_()
        start = state[ix[:, 0]]
        target = state[ix[:, -1]]
        predicted = net.rollout(start, u)[:, -1]
        assert (predicted - target).abs().mean() < (start - target).abs().mean()
        (gradient,) = torch.autograd.grad(predicted.sum(), u)
        assert gradient[:, 0].mean() > 0
        assert all(not weight.requires_grad for weight in net.parameters())


def test_aggregation_preserves_prior_order_and_forks_independent_rounds() -> None:
    initial = {"c": "3", "b": "2"}
    assert aggregate_episodes({"a": "1", "b": "2", "c": "3"}, initial) == ["c", "b", "a"]
    assert aggregate_episodes({"b": "2", "d": "4", "c": "3"}, initial) == ["c", "b", "d"]


@pytest.mark.parametrize("episodes", [{}, {"a": "relabel"}])
def test_continuation_keeps_prior_supervision(episodes: dict[str, str]) -> None:
    with pytest.raises(ValueError, match="episode in continuation: a"):
        aggregate_episodes(episodes, {"a": "original"})
