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

"""Train an optional wrist residual on measured SONIC rollouts, using SuperMimic."""

from __future__ import annotations

import argparse
import hashlib
from itertools import pairwise
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation
from supermimic.learners.policy_learner import BpttPolicyLearner, BpttPolicyLearnerCfg
from supermimic.learners.wm_learner import WorldModelLearner, WorldModelLearnerCfg
from tensordict import TensorDict
import torch
from torch import Tensor, nn

from dimos.autoresearch.sampling import SuccessGuidedSampler
from dimos.robot.unitree.g1.carry import (
    ACTION_STRIDE,
    PITCH_RESPONSE,
    CarryActor,
    carry_observation,
)

# Channels are pelvis up XY, wrist up ZZ, tote lean XY, worst bottle tilt
# (radians) and minimum finger support (N). Only the first four go to the actor.
CENTER = torch.tensor([0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 15.0])
SCALE = torch.tensor([0.1, 0.08, 0.15, 0.15, 0.16, 0.16, 0.4, 10.0])
ACTION_RAD = 0.18
MODEL_HORIZON = 6
ACTOR_HORIZON = 10
PRACTICE_S = 16.2
RESPONSE = 1 - (1 - PITCH_RESPONSE) ** ACTION_STRIDE
DT = ACTION_STRIDE / 50
CHANNELS = len(CENTER)


def episode(path: Path) -> tuple[Tensor, Tensor]:
    """Pair causal inputs at t with audit labels and the command applied at t."""
    with np.load(path) as a:
        indexes = np.flatnonzero(a["phase"] == "carry")
        # End before the deterministic blend to the unmodified set-down.
        sample = np.arange(0, min(len(indexes), round(PRACTICE_S * 50)), ACTION_STRIDE)
        selected = indexes[sample]
        q = a["measured_wxyz"][selected]
        observation = np.stack([carry_observation(frame) for frame in q])
        # Grader samples start one physics step after each command.
        previous = selected - 1
        prop = a["loads"][previous, :, 3:7]
        support = a["contact"][previous, 13:17].min(axis=1)
        request, applied = a["excitation"].T
    # Convert the audited tote normal to pelvis heading in PackingSite.frame.
    heading = Rotation.from_quat(q[:, 0], scalar_first=True).as_euler("ZYX")[:, 0]
    normal = Rotation.from_quat(prop[:, 0], scalar_first=True).apply([0.0, 0.0, 1.0])
    lean = Rotation.from_euler("z", (np.pi - heading)[:, None]).apply(normal)[:, :2]
    vertical = 1 - 2 * np.square(prop[:, 1:, 1:3]).sum(axis=2)
    bottle = np.arccos(vertical.clip(-1, 1)).max(axis=1)
    raw = torch.tensor(np.column_stack((observation, lean, bottle, support)), dtype=torch.float32)
    state = (raw - CENTER) / SCALE
    prior = torch.tensor(np.r_[0.0, applied][sample] / ACTION_RAD, dtype=torch.float32)
    action = torch.tensor(request[sample, None] / ACTION_RAD, dtype=torch.float32)
    elapsed = torch.tensor(sample / 400 - 1, dtype=torch.float32)
    # The model also sees the previous sample and clock for history and gait.
    return torch.cat((state[1:], state[:-1], prior[1:, None], elapsed[1:, None]), dim=1), action[1:]


class Representation(nn.Module):
    dt = DT
    LOSS_WEIGHT_CONFIG = {"payload": "nominal_error_body_vel"}

    def represent(self, state: Tensor) -> Tensor:
        return state[..., :CHANNELS]

    def extract_aux_state(self, state: Tensor) -> Tensor:
        return state[..., CHANNELS:]

    def loss_blocks(self, state: Tensor, aux: Tensor) -> dict[str, Tensor]:
        return {"payload": state}


class Dynamics(nn.Module):
    """Short-horizon response of the closed loop, including grasp and load."""

    def __init__(self) -> None:
        super().__init__()
        self.delta = nn.Sequential(
            nn.Linear(2 * CHANNELS + 3, 64),
            nn.SiLU(),
            nn.Linear(64, 64),
            nn.SiLU(),
            nn.Linear(64, CHANNELS),
        )

    def forward(
        self, state: Tensor, action: Tensor, aux: Tensor, context: Tensor
    ) -> tuple[Tensor, Tensor]:
        previous, pitch, clock = aux[:, :CHANNELS], aux[:, -2:-1], aux[:, -1:]
        applied = pitch + RESPONSE * (action - pitch)
        features = torch.cat((state, state - previous, pitch, applied - pitch, clock), dim=1)
        return torch.cat((state, applied, clock + DT / 8), dim=1), state + self.delta(features)


class Actor(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.linear = nn.Linear(5, 1)
        nn.init.zeros_(self.linear.weight)
        nn.init.zeros_(self.linear.bias)

    def forward(self, obs: TensorDict) -> Tensor:
        return torch.tanh(self.linear(obs["actor"]))

    def export(self) -> CarryActor:
        # Fold normalization into the affine coefficients for NumPy inference.
        w = self.linear.weight.detach()[0]
        gains = w / torch.cat((SCALE[:4], torch.tensor([ACTION_RAD])))
        bias = self.linear.bias.item() - torch.dot(gains[:4], CENTER[:4]).item()
        return CarryActor.model_validate(
            dict(weights=gains.tolist(), bias=bias, scale_rad=ACTION_RAD)
        )


class Practice:
    """Differentiable practice episodes. All scoring stays in the experiment."""

    def __init__(self, dynamics: Dynamics, rep: Representation, effort: float) -> None:
        self.dynamics = dynamics
        self.representation = rep
        self.effort = effort

    def observe(self) -> TensorDict:
        x = torch.cat((self.state[:, :4], self.aux[:, CHANNELS : CHANNELS + 1]), dim=1)
        return TensorDict({"actor": x, "critic": self.state}, batch_size=[len(x)], device="cpu")

    def reset(self, start: TensorDict) -> TensorDict:
        self.state = self.representation.represent(start["state"])
        self.aux = self.representation.extract_aux_state(start["state"])
        self.success = torch.ones(len(self.state), dtype=torch.bool)
        return self.observe()

    def step(self, action: Tensor) -> tuple[TensorDict, Tensor, Tensor]:
        move = action[:, 0] - self.aux[:, CHANNELS]
        self.aux, self.state = self.dynamics(self.state, action, self.aux, action)
        lean = self.state[:, 4:6].square().sum(dim=1)
        bottle = self.state[:, 6]
        pads = self.state[:, 7] * 10 + 15
        self.success &= (
            (lean.detach() < (0.14 / 0.16) ** 2)
            & (bottle.detach() < 0.349 / 0.4)
            & (pads.detach() >= 1)
        )
        cost = lean + 0.45 * bottle.square() + ((5 - pads).relu() / 5).square()
        cost = cost + self.effort * action[:, 0].square() + 0.75 * move.square()
        reward = DT * (1 - cost)
        return self.observe(), reward, torch.zeros_like(reward)


def fit_world(
    data: Tensor, actions: Tensor, train: Tensor, valid: Tensor, count: int
) -> tuple[Dynamics, Representation, dict[str, Any]]:
    model = Dynamics()
    rep = Representation()
    cfg = WorldModelLearnerCfg(horizon=MODEL_HORIZON, batch_size=256, lr=0.003)
    learner = WorldModelLearner(model, rep, cfg)
    window = torch.arange(cfg.horizon + 1)
    for _ in range(count):
        start = train[torch.randint(len(train), (cfg.batch_size,))]
        index = start[:, None] + window
        batch = TensorDict(
            {
                "state": data[index],
                "action": actions[index],
                "sim_ctx": torch.zeros(cfg.batch_size, len(window), 1),
            },
            batch_size=[cfg.batch_size],
            device="cpu",
        )
        losses = learner.update([batch])
    with torch.no_grad():
        first = data[valid]
        x = rep.represent(first)
        aux = rep.extract_aux_state(first)
        for k in range(cfg.horizon):
            aux, x = model(x, actions[valid + k], aux, x)
        target = rep.represent(data[valid + cfg.horizon])

        def errors(pred: Tensor) -> list[float]:
            diff = (pred - target) * SCALE
            return [
                float(torch.rad2deg(diff[:, 4:6].square().sum(1).mean().sqrt())),
                float(torch.rad2deg(diff[:, 6].square().mean().sqrt())),
            ]

        metrics = dict(
            loss=float(losses["Loss/state"]),
            duration_s=cfg.horizon * DT,
            rmse_deg=errors(x),
            persistence_deg=errors(rep.represent(first)),
        )
    return model, rep, metrics


def fit_actor(
    data: Tensor,
    buckets: list[np.ndarray],
    model: Dynamics,
    rep: Representation,
    args: argparse.Namespace,
    sgs: bool,
) -> tuple[CarryActor, dict[str, Any]]:
    actor = Actor()
    env = Practice(model, rep, args.effort)
    cfg = BpttPolicyLearnerCfg(lr=0.014, horizon=ACTOR_HORIZON, batch_size=256)
    learner = BpttPolicyLearner(actor, env, cfg)
    # A reset configuration specifies the receiving approach and quarter of
    # the loaded walk. Draw a measured start from that bucket on every reset.
    sampler = SuccessGuidedSampler(len(buckets), concentration=1.0 if sgs else 0.0)
    rng = np.random.default_rng(args.seed)
    draws = np.zeros(len(buckets), dtype=np.int64)
    log = []
    for update in range(args.actor_steps):
        picks = sampler.sample(rng, cfg.batch_size)
        draws += np.bincount(picks, minlength=len(draws))
        row = np.empty_like(picks)
        for i, ids in enumerate(buckets):
            row[picks == i] = rng.choice(ids, int((picks == i).sum()))
        starts = TensorDict({"state": data[row]}, batch_size=[cfg.batch_size], device="cpu")
        stats = learner.update([starts])
        for key, outcome in zip(picks, env.success.tolist(), strict=True):
            sampler.observe(int(key), outcome)
        if update % 20 == 0 or update + 1 == args.actor_steps:
            log.append(
                dict(
                    step=update + 1,
                    reward=float(stats["Policy/reward"]),
                    success=env.success.float().mean().item(),
                    p=sampler.probabilities().tolist(),
                )
            )
    return actor.export(), dict(reset_counts=draws.tolist(), progress=log)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "manifest",
        type=Path,
        help="JSON, development groups of training traces and a separate model validation list",
    )
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=1427)
    parser.add_argument("--model-steps", type=int, default=800)
    parser.add_argument("--actor-steps", type=int, default=200)
    parser.add_argument("--effort", type=float, default=0.4)
    args = parser.parse_args()
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    manifest = json.loads(args.manifest.read_bytes())
    grouped = [(i, p) for i, group in enumerate(manifest["train"]) for p in group]
    group = [i for i, _ in grouped]
    paths = [args.manifest.parent / p for p in [f for _, f in grouped] + manifest["validation"]]
    samples = [episode(p) for p in paths]
    data, actions = (torch.cat(part) for part in zip(*samples, strict=True))
    # Enumerate only windows contained within a single recorded episode.
    # A failed grip contributes its available transitions, never padding.
    offsets = np.cumsum([0] + [len(x) for x, _ in samples])
    windows = [torch.arange(a, b - MODEL_HORIZON) for a, b in pairwise(offsets)]
    train = torch.cat(windows[: len(grouped)])
    valid = torch.cat(windows[len(grouped) :])
    buckets = []
    for g in range(len(manifest["train"])):
        for quarter in np.array_split(np.arange(round(PRACTICE_S / DT) - 1 - ACTOR_HORIZON), 4):
            buckets.append(
                np.concatenate(
                    [
                        offsets[i] + quarter[quarter + ACTOR_HORIZON < len(samples[i][0])]
                        for i in range(len(group))
                        if group[i] == g
                    ]
                )
            )
    model, rep, report = fit_world(data, actions, train, valid, args.model_steps)
    print("model", report, flush=True)
    args.output.mkdir()
    torch.save(model.state_dict(), args.output / "model.pt")
    result: dict[str, Any] = dict(
        seed=args.seed,
        model_steps=args.model_steps,
        actor_steps=args.actor_steps,
        effort=args.effort,
        train_windows=len(train),
        model_validation_windows=len(valid),
        model=report,
        source={
            str(p.relative_to(args.manifest.parent)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in paths
        },
    )
    for key in ("sgs", "uniform"):
        policy, log = fit_actor(data, buckets, model, rep, args, key == "sgs")
        print(key, policy, log["reset_counts"], flush=True)
        (args.output / f"{key}.json").write_text(policy.model_dump_json(indent=2))
        result[key] = log
    (args.output / "training.json").write_text(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
