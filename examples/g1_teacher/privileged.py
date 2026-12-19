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

"""Fit a privileged feedback actor through short rollouts of measured dynamics.

Replay is [episode, time, feature], with T normalized commands and T+1 states
per trajectory. The task supplies scaled states and a differentiable reward.
Only measured states start a window. No transition crosses an episode boundary.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
import json
from pathlib import Path
from time import perf_counter
from typing import TYPE_CHECKING, Any, cast

import numpy as np
from numpy.typing import NDArray
from supermimic.learners.policy_learner import BpttPolicyLearner, BpttPolicyLearnerCfg
from supermimic.learners.wm_learner import WorldModelLearner, WorldModelLearnerCfg
from tensordict import TensorDict  # type: ignore[import-untyped]
import torch
from torch import Tensor, nn

from dimos.autoresearch.sequence import ResponseModel

if TYPE_CHECKING:
    from supermimic.envs.world_model_env import WorldModelEnv
    from supermimic.models import Dynamics as UpstreamDynamics
    from supermimic.representations import StateRepresentation

Array = NDArray[np.float32]
Reward = Callable[[Tensor, Tensor], Tensor]
Transition = Callable[[Tensor, Tensor, Tensor], Tensor]


class Representation(nn.Module):
    """Fixed task scales make unit error equally costly across channels."""

    LOSS_WEIGHT_CONFIG = {"channels": "nominal_error_body_vel"}

    def __init__(self, dt: float) -> None:
        super().__init__()
        self.dt = dt

    def represent(self, state: Tensor) -> Tensor:
        return state

    def extract_aux_state(self, state: Tensor) -> Tensor:
        return state[..., :0]

    def loss_blocks(self, state: Tensor, aux: Tensor) -> dict[str, Tensor]:
        return {"channels": state}


class Dynamics(nn.Module):
    """Predict the change in privileged state over one decision interval."""

    def __init__(self, n_state: int, n_action: int, transition: Transition | None = None) -> None:
        super().__init__()
        self.dims = (n_state, n_action)
        self.transition = transition
        self.response = ResponseModel(n_state, n_action)
        final = cast("nn.Linear", self.response.net[-1])
        nn.init.zeros_(final.weight)
        nn.init.zeros_(final.bias)

    def forward(
        self, state: Tensor, action: Tensor, aux: Tensor, context: Tensor
    ) -> tuple[Tensor, Tensor]:
        pred = self.response(state, action)
        if self.transition is not None:
            pred = self.transition(state, action, pred)
        return aux, pred

    def rollout(self, state: Tensor, actions: Tensor) -> Tensor:
        predictions = []
        for action in actions.unbind(1):
            _, state = self(state, action, state, state)
            predictions.append(state)
        return torch.stack(predictions, dim=1)

    @torch.no_grad()
    def predict(self, initial: Array, actions: Array) -> Array:
        """Roll out [batch, T, actions], returning each predicted successor."""
        return self.rollout(
            torch.as_tensor(initial, dtype=torch.float32),
            torch.as_tensor(actions, dtype=torch.float32),
        ).numpy()


def load_dynamics(path: Path, transition: Transition | None = None) -> Dynamics:
    saved = torch.load(path, map_location="cpu", weights_only=True)
    n_state, n_action = saved["dimensions"]
    model = Dynamics(n_state, n_action, transition)
    model.load_state_dict(saved["weights"])
    return model.eval()


class Actor(nn.Module):
    def __init__(self, n_state: int, n_action: int) -> None:
        super().__init__()
        self.hidden = nn.Linear(n_state, 48)
        self.output = nn.Linear(48, n_action)
        nn.init.zeros_(self.output.weight)
        nn.init.zeros_(self.output.bias)

    def forward(self, obs: TensorDict) -> Tensor:
        return torch.tanh(self.output(torch.tanh(self.hidden(obs["actor"]))))

    @torch.no_grad()
    def save(self, path: Path) -> None:
        np.savez(
            path,
            hidden=self.hidden.weight.T.numpy(),
            hidden_bias=self.hidden.bias.numpy(),
            output=self.output.weight.T.numpy(),
            output_bias=self.output.bias.numpy(),
        )


class Practice:
    """SuperMimic backpropagates through this model while holding its weights fixed."""

    def __init__(self, dynamics: Dynamics, rep: Representation, reward: Reward) -> None:
        self.dynamics = dynamics
        self.representation = rep
        self.reward = reward

    def observe(self) -> TensorDict:
        return TensorDict(
            {"actor": self.state, "critic": self.state}, batch_size=[len(self.state)], device="cpu"
        )

    def reset(self, start: TensorDict) -> TensorDict:
        self.state = start["state"]
        return self.observe()

    def step(self, action: Tensor) -> tuple[TensorDict, Tensor, Tensor]:
        _, self.state = self.dynamics(self.state, action, self.state, self.state)
        score = self.reward(self.state, action)
        return self.observe(), score, torch.zeros_like(score)


@dataclass
class Fit:
    dynamics: Dynamics
    actor: Actor
    report: dict[str, Any]

    def save(self, directory: Path) -> None:
        directory.mkdir(parents=True, exist_ok=True)
        self.actor.save(directory / "actor.npz")
        torch.save(
            {"dimensions": self.dynamics.dims, "weights": self.dynamics.state_dict()},
            directory / "dynamics.pt",
        )
        (directory / "training.json").write_text(json.dumps(self.report, indent=2))


def windows(values: Array, size: int) -> Tensor:
    data = torch.as_tensor(values, dtype=torch.float32)
    return data.unfold(1, size, 1).movedim(-1, 2).flatten(0, 1)


@torch.no_grad()
def validate(
    model: Dynamics, states: Array, actions: Array, reward: Reward, horizon: int
) -> dict[str, Any]:
    x = windows(states, horizon + 1)
    u = windows(actions, horizon)
    pred = model.rollout(x[:, 0], u)
    target = x[:, 1:]
    mse = (pred - target).square()
    # Give the persistence baseline the same known clock and command updates.
    base = x[:, 0]
    persisted = []
    for action in u.unbind(1):
        if model.transition is not None:
            base = model.transition(base, action, base)
        persisted.append(base)
    reference = torch.stack(persisted, dim=1)
    persistence = (reference - target).square()

    def total(trajectory: Tensor) -> Tensor:
        scores = reward(trajectory.flatten(0, 1), u.flatten(0, 1))
        return scores.view(len(x), horizon).sum(1)

    return dict(
        validation_windows=len(x),
        rmse_by_step=mse.mean((0, 2)).sqrt().tolist(),
        persistence_by_step=persistence.mean((0, 2)).sqrt().tolist(),
        terminal_rmse_by_channel=mse[:, -1].mean(0).sqrt().tolist(),
        terminal_persistence_by_channel=persistence[:, -1].mean(0).sqrt().tolist(),
        return_rmse=(total(pred) - total(target)).square().mean().sqrt().item(),
        persistence_return_rmse=(total(reference) - total(target)).square().mean().sqrt().item(),
    )


def fit(
    states: Array,
    actions: Array,
    reward: Reward,
    *,
    valid_states: Array,
    valid_actions: Array,
    transition: Transition | None = None,
    seed: int = 1709,
    model_steps: int = 800,
    actor_steps: int = 200,
    horizon: int = 8,
    batch_size: int = 128,
    dt: float = 0.1,
    model_lr: float = 0.003,
    actor_lr: float = 0.002,
) -> Fit:
    """Train on complete development episodes, with separate validation episodes."""
    torch.manual_seed(seed)
    x = windows(states, horizon + 1)
    u = windows(actions, horizon)
    # SuperMimic accepts equal-length replay fields, ignoring the last action.
    u = torch.nn.functional.pad(u, (0, 0, 0, 1))
    report: dict[str, Any] = dict(
        seed=seed,
        model_steps=model_steps,
        actor_steps=actor_steps,
        horizon=horizon,
        batch_size=batch_size,
        model_lr=model_lr,
        actor_lr=actor_lr,
        dt=dt,
        train_windows=len(x),
        train_episodes=len(states),
        validation_episodes=len(valid_states),
    )
    start = perf_counter()
    dynamics = Dynamics(x.size(-1), u.size(-1), transition)
    rep = Representation(dt)
    learner = WorldModelLearner(
        # Upstream annotates its concrete robot classes. These adapters implement
        # only the methods used by the CPU learners.
        cast("UpstreamDynamics", dynamics),
        cast("StateRepresentation", rep),
        WorldModelLearnerCfg(horizon=horizon, lr=model_lr, batch_size=batch_size),
    )
    context = torch.zeros(batch_size, horizon + 1, 1)
    for _ in range(model_steps):
        ix = torch.randint(len(x), (batch_size,))
        batch = TensorDict(
            {"state": x[ix], "action": u[ix], "sim_ctx": context},
            batch_size=[batch_size],
            device="cpu",
        )
        losses = learner.update([batch])
    report.update(model_seconds=perf_counter() - start, model_loss=float(losses["Loss/state"]))
    report.update(validate(dynamics.eval(), valid_states, valid_actions, reward, horizon))
    start = perf_counter()
    actor = Actor(*dynamics.dims)
    env = Practice(dynamics, rep, reward)
    policy = BpttPolicyLearner(
        actor,
        cast("WorldModelEnv", env),
        BpttPolicyLearnerCfg(horizon=horizon, lr=actor_lr, batch_size=batch_size),
    )
    rewards = []
    for _ in range(actor_steps):
        ix = torch.randint(len(x), (batch_size,))
        starts = TensorDict({"state": x[ix, 0]}, batch_size=[batch_size], device="cpu")
        stats = policy.update([starts])
        rewards.append(float(stats["Policy/reward"]) * dt)
    report.update(actor_seconds=perf_counter() - start, imagined_reward_per_step=rewards)
    return Fit(dynamics, actor.eval(), report)
