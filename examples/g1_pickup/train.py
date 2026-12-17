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

"""Two matched closed-loop policies on the same recorded approaches."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
from typing import Any

from contact import ContactField
from dynamics import Step, rotate
import numpy as np
import torch
from torch import Tensor
from torch.nn import functional
from visual_mimic import SensorPolicy, export, paired_policy, predict

from dimos.robot.unitree.g1.pickup_observation import CELL, SIDE

HORIZON = 3


class Replay:
    """Never cross a reset in a state, a previous observation or an imagined branch."""

    def __init__(self, paths: list[Path]):
        data = []
        self.names = []
        for path in paths:
            with np.load(path) as sample:
                n = len(sample["view"])
                if n <= HORIZON:
                    continue
                data.append({k: torch.from_numpy(sample[k]).float() for k in sample.files})
                self.names.append(path.stem)
        self.s, self.h, self.u, self.view, self.ref = [
            torch.cat([row[k] for row in data]) for k in ("state", "prop", "action", "view", "ref")
        ]
        count = torch.cat([torch.arange(len(x["view"])) for x in data])
        left = torch.cat([torch.arange(len(x["view"]) - 1, -1, -1) for x in data])
        self.world = torch.where(left >= HORIZON)[0]
        self.policy = torch.where((torch.cat([x["lower"] for x in data]) > 0) & (left >= HORIZON))[
            0
        ]
        self.early = self.policy[count[self.policy] < 9]
        self.prev = torch.arange(len(self.s)) - (count > 0).long()
        self.plan = torch.cat((self.ref.diff(dim=0), self.s[:, 6:7].diff(dim=0)), 1)

    def history(self, ix: Tensor) -> Tensor:
        return torch.stack((self.h[self.prev[ix]], self.h[ix]), dim=1)


def sample(items: Tensor, n: int) -> Tensor:
    return items[torch.randint(len(items), (n,))]


def discrepancy(a: Tensor, b: Tensor) -> Tensor:
    return functional.smooth_l1_loss(a, b, beta=0.4)


def fit_world(net: Step, dev: Replay, iterations: int) -> None:
    optimizer = torch.optim.AdamW(net.parameters(), lr=0.002)
    for it in range(iterations):
        i = sample(dev.world, 96)
        s, h = dev.s[i], dev.h[i]
        loss = s.new_zeros(())
        for t in range(HORIZON):
            j = i + t
            s, h = net(s, h, dev.u[j], dev.plan[j])
            loss = loss + discrepancy(s, dev.s[j + 1]) + discrepancy(h[:, :3], dev.h[j + 1, :3])
        optimizer.zero_grad()
        torch.autograd.backward(loss)
        optimizer.step()
        if it % 100 == 0:
            print("dynamics", it, round(loss.item(), 5), flush=True)
    net.eval().requires_grad_(False)


@torch.no_grad()
def measure_world(net: Step, val: Replay) -> dict[str, Any]:
    ix = val.world
    s, h = val.s[ix], val.h[ix]
    report = {}
    for t in range(HORIZON):
        j = ix + t
        s, h = net(s, h, val.u[j], val.plan[j])
        for name, ids in [("pad", slice(0, 3)), ("bottle", slice(7, 10))]:
            truth = val.s[j + 1, ids]
            for kind, pred in [("model", s[:, ids]), ("persistence", val.s[ix, ids])]:
                report[f"{name}_{kind}_{t + 1}_mm"] = float(
                    torch.linalg.vector_norm(truth - pred, dim=1).mean() * 10
                )
    return report


def relative(s: Tensor) -> Tensor:
    """Displacement of the grasp section relative to the measured pinch center, cm."""
    obj = rotate(s[:, 10:13] * 0.1)
    target: Tensor = s[:, 7:9] + 9.3 * obj[:, :2, 2]
    return target - s[:, :2]


def teacher(s: Tensor, h: Tensor) -> Tensor:
    # Align just behind center along the oblique pinch axis. The other
    # axis should be symmetric between the pads before either makes contact.
    xy = relative(s)
    desired = xy - h[:, :2] + s.new_tensor([-0.7, 0])
    return torch.cat((xy, desired), dim=1)


@torch.no_grad()
def imagined_view(d: Replay, i: Tensor, s: Tensor) -> Tensor:
    # Local, orthographic reprojection of the recorded depth. The background
    # is approximated by a translation over this short branch. No renderer gradient.
    shift = (s[:, :2] - s[:, 7:9]) - (d.s[i, :2] - d.s[i, 7:9])
    theta = torch.eye(2, 3).repeat(len(i), 1, 1)
    theta[:, :, 2] = shift.flip(1) * (0.02 / (SIDE * CELL))
    view = d.view[i, None]
    grid = functional.affine_grid(theta, list(view.shape), align_corners=False)
    return functional.grid_sample(view, grid, align_corners=False)[:, 0]


def fit_policy(
    net: Step, d: Replay, blind: bool, seed: int, warm: int, updates: int, augment: bool
) -> Any:
    torch.manual_seed(seed)
    policy = paired_policy((SIDE, SIDE), 9, 4, 2, 2)
    optimizer = torch.optim.AdamW(policy.parameters(), lr=0.001)
    for it in range(warm + updates):
        # Both routes see each reset, then their own actions drive the branches apart.
        index = torch.cat((sample(d.policy, 16), sample(d.early, 16))).repeat(2)
        s, history = d.s[index], d.history(index)
        objective = s.new_zeros(())
        rollout = it >= warm
        if it == warm:
            for g in optimizer.param_groups:
                g["lr"] = 0.00022
        for t in range(HORIZON if rollout else 1):
            j = index + t
            if not rollout and augment:
                # Translate the visible patch before the fingers descend into
                # it. The paired teacher gets the same metric displacement.
                delta = torch.randint(-6, 7, (32, 2)).repeat(2, 1) * CELL * 100
                s = s.clone()
                s[:, 7:9] += delta * (s[:, 2:3] > 14)
            ref = teacher(s, history[:, -1]).detach()
            view = d.view[j] if (rollout or not augment) and t == 0 else imagined_view(d, j, s)
            if blind:
                view = torch.zeros_like(view)
            action, alignment = predict(policy, ref, view, history)
            imitation = discrepancy(action, ref[:, 2:])
            objective = objective + imitation + 0.6 * alignment
            if rollout:
                next_s, next_h = net(s, history[:, -1], action, d.plan[j])
                xy = relative(next_s)
                # Penalize sideways pad misalignment, early bottle displacement,
                # tipping and changes of command during the descent.
                aim = discrepancy(xy[:, 1], torch.zeros_like(xy[:, 1])) + 0.35 * discrepancy(
                    xy[:, 0], torch.full_like(xy[:, 0], 0.7)
                )
                motion = discrepancy(next_s[:, 7:9], s[:, 7:9]) + discrepancy(
                    next_s[:, 10:12], torch.zeros_like(next_s[:, 10:12])
                )
                smooth = discrepancy(action, history[:, -1, -2:])
                objective = objective + 0.6 * aim + 0.45 * motion + 0.08 * smooth
                history = torch.stack((history[:, -1], next_h), dim=1)
                s = next_s
        optimizer.zero_grad()
        torch.autograd.backward(objective)
        optimizer.step()
        if it % 100 == 0 or it + 1 == warm + updates:
            print(
                "proprio" if blind else "depth",
                it,
                round(imitation.item(), 4),
                round(objective.item(), 4),
                flush=True,
            )
    return policy.eval()


@torch.no_grad()
def assess(model: Any, val: Replay, blind: bool, path: Path) -> dict[str, Any]:
    actor = SensorPolicy(model).eval()
    i = val.early
    x = val.view[i]
    h = val.history(i)
    target = teacher(val.s[i], h[:, -1])[:, 2:]
    if blind:
        x = torch.zeros_like(x)
    u = actor(x, h)
    shuffled = actor(x.roll(9, 0), h)
    return dict(
        descent_xy_mae_mm=((target - u).abs().mean(0) * 10).tolist(),
        raw_xy_mae_mm=(target.abs().mean(0) * 10).tolist(),
        swapped_xy_mae_mm=((target - shuffled).abs().mean(0) * 10).tolist(),
        parameters=sum(p.numel() for p in actor.parameters()),
        export_max_abs_error=export(model, path, x[:20], h[:20]),
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seed", type=int, default=1097)
    parser.add_argument("--world", type=int, default=600)
    parser.add_argument("--warm", type=int, default=480)
    parser.add_argument("--updates", type=int, default=180)
    parser.add_argument(
        "--initial",
        action="store_true",
        help="Reproduce the first collection before adding on-policy episodes",
    )
    args = parser.parse_args()
    torch.manual_seed(args.seed)
    torch.set_num_threads(2)
    args.out.mkdir(exist_ok=True, parents=True)
    files = args.root / "windows"
    paths = sorted(
        p for p in files.glob("*.npz") if p.stem.startswith(("practice", "shift", "round"))
    )
    checks = sorted(files.glob("check*.npz"))
    if args.initial:
        paths = [p for p in paths if p.stem < "practice55" or "shift24" <= p.stem <= "shift28"]
        checks = checks[:7]
    dev, val = Replay(paths), Replay(checks)
    start = time.monotonic()
    report = dict(
        seed=args.seed,
        initial=args.initial,
        train=dev.names,
        validation=val.names,
        world_steps=args.world,
        pretraining=args.warm,
        rollouts=args.updates,
        n=len(dev.world),
    )
    net = Step(ContactField(torch.load(args.root / "input/field.pt", weights_only=True)))
    fit_world(net, dev, args.world)
    report["world"] = measure_world(net, val)
    print(report["world"], flush=True)
    torch.save(net.state_dict(), args.out / "model.pt")
    for branch in ("vision", "proprio"):
        model = fit_policy(
            net, dev, branch == "proprio", args.seed, args.warm, args.updates, not args.initial
        )
        report[branch] = assess(model, val, branch == "proprio", args.out / f"{branch}.onnx")
        print(branch, report[branch], flush=True)
        report["seconds"] = time.monotonic() - start
        (args.out / "fit.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
