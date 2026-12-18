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


"""Distill a continuous policy using the pinned upstream SuperVisualMimic model."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
import torch
from torch import Tensor
from visual_mimic import SensorPolicy, export, paired_policy, train_sequences

from dimos.autoresearch.sequence import ResponseModel, fit_response, windows


def data(files: list[Path], horizon: int) -> dict[str, Any]:
    rows = []
    indices = []
    offset = 0
    for p in files:
        with np.load(p) as z:
            r = {
                k: z[k]
                for k in (
                    "privileged",
                    "image",
                    "history",
                    "command",
                    "drive",
                    "hand",
                    "phase",
                    "attempt",
                    "tick",
                )
            }
        indices.append(windows(r["attempt"], r["tick"], horizon, 10) + offset)
        offset += len(r["tick"])
        rows.append(r)
    result = {k: np.concatenate([r[k] for r in rows]) for k in rows[0]}
    result["windows"] = torch.from_numpy(np.concatenate(indices))
    for k in ("privileged", "image", "history", "command", "drive"):
        result[k] = torch.from_numpy(result[k].astype(np.float32))
    result["state"] = result["privileged"][:, :9]
    result["inputs"] = torch.cat([result["drive"], result["history"][:, -1, :10]], -1)
    return result


@torch.no_grad()
def response_errors(net: ResponseModel, rows: dict[str, Any]) -> dict[str, Any]:
    ix = rows["windows"][:, :4]
    state = rows["state"][ix]
    pred = net.rollout(state[:, 0], rows["inputs"][ix[:, :-1]])

    def error(x: Tensor) -> dict[str, list[float]]:
        absolute = (x - state[:, 1:]).abs().mean(0)
        return dict(
            pinch_mm=(absolute[:, :3].mean(-1) * 50).tolist(),
            bottle_mm=(absolute[:, 3:6].mean(-1) * 150).tolist(),
            up=absolute[:, 6:].mean(-1).tolist(),
        )

    return dict(model=error(pred), persistence=error(state[:, :1]))


def motion_loss(net: ResponseModel, rows: dict[str, Any], ix: Tensor, u: Tensor) -> Tensor:
    """Differentiate the predicted pinch and insertion errors over 600 ms.

    Re-anchor each rollout to its measured no-residual path. Use the difference
    between two predictions from the same start to cancel local model bias.
    Actions perturb post-IK targets. Gripper commands are supervised separately.
    """
    s = rows["state"][ix]
    drives = rows["inputs"][ix[:, :-1]]
    corrected = torch.cat([drives[:, :, :6] + u[:, :-1, :6], drives[:, :, 6:]], -1)
    nominal = net.rollout(s[:, 0], drives)
    adjusted = net.rollout(s[:, 0], corrected)
    states = s[:, 1:] + (adjusted - nominal)
    # Phase order matches the observation encoder. Score grasp alignment at
    # closing, pocket XY at set/release and tilt only while in the hand.
    phase: Tensor = rows["history"][ix[:, 1:], -1, :9]
    close = phase[:, :, 2]
    place = phase[:, :, 5] + phase[:, :, 6]
    held = phase[:, :, 3:6].sum(-1)

    def cost(a: Tensor) -> Tensor:
        return torch.nn.functional.smooth_l1_loss(
            a, torch.zeros_like(a), beta=0.1, reduction="none"
        ).mean(-1)

    return (
        0.1
        * (
            close * cost(states[:, :, :2])
            + place * cost(states[:, :, 3:5] * 3)
            + held * cost(states[:, :, 6:8])
        ).mean()
    )


@torch.no_grad()
def score(actor: SensorPolicy, a: dict[str, Any]) -> dict[str, Any]:
    v, h, y = a["image"], a["history"], a["command"]

    def run(x: Tensor) -> Tensor:
        return torch.cat([actor(x[i : i + 128], h[i : i + 128]) for i in range(0, len(h), 128)])

    out = run(v)
    shuffled = run(v[torch.randperm(len(v))])
    err = (out - y).abs()
    return dict(
        frames=len(v),
        mean_abs=float(err.mean()),
        zero=float(y.abs().mean()),
        shuffled=float((shuffled - y).abs().mean()),
        mean_image_effect=float((shuffled - out).abs().mean()),
        per_output=err.mean(0).tolist(),
        by_phase={str(p): float(err[a["phase"] == p].mean()) for p in np.unique(a["phase"])},
    )


def train(source: Path, out: Path, steps: int, seed: int) -> None:
    torch.set_num_threads(3)
    torch.manual_seed(seed)
    groups = {}
    for path in sorted(source.glob("*.npz")):
        with np.load(path) as a:
            groups[path] = str(a["group"])
    # Hold a complete start out of the fit and diagnostics of other starts.
    key = sorted(set(groups.values()))[0]
    train_files = [p for p, g in groups.items() if g != key]
    valid_files = [p for p, g in groups.items() if g == key]
    tr = data(train_files, 5)
    val = data(valid_files, 5)
    out.mkdir(parents=True, exist_ok=True)
    print("Train/diagnostic", len(tr["image"]), len(val["image"]), len(groups), key, flush=True)
    actor = paired_policy(
        tuple(tr["image"].shape[1:]),
        tr["history"].shape[-1],
        tr["privileged"].shape[1],
        tr["command"].shape[1],
        tr["history"].shape[1],
    )
    world = ResponseModel(tr["state"].shape[1], tr["inputs"].shape[1])
    fit_response(
        world, tr["state"], tr["inputs"], tr["windows"][:, :4], steps=1800, batch=128, seed=seed
    )
    response = response_errors(world, val)
    print("response", response, flush=True)
    torch.save(world.state_dict(), out / "response.pt")
    losses = train_sequences(
        actor,
        tr["privileged"],
        tr["image"],
        tr["history"],
        tr["command"],
        tr["windows"],
        objective=lambda ix, u: motion_loss(world, tr, ix, u),
        steps=steps,
        batch=16,
        retention=0.8**10,
        seed=seed,
    )
    actor.eval()
    torch.save(actor.state_dict(), out / "paired.pt")
    sensor = SensorPolicy(actor).eval()
    validation = score(sensor, val)
    print(validation, flush=True)
    error = export(actor, out / "motion.onnx", val["image"][:64], val["history"][:64])
    info = dict(
        seed=seed,
        steps=steps,
        torch=torch.__version__,
        loss=losses,
        fit_frames=len(tr["history"]),
        supervised_frames=int(tr["windows"][:, 1:].unique().numel()),
        windows=len(tr["windows"]),
        response=response,
        validation=validation,
        hands=np.bincount(tr["hand"]).tolist(),
        validation_group=key,
        counts={str(p): int(sum(tr["phase"] == p)) for p in np.unique(tr["phase"])},
        fit=[p.name for p in train_files],
        held=[p.name for p in valid_files],
        files={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in groups},
        onnx_max_error=error,
        sha256=hashlib.sha256((out / "motion.onnx").read_bytes()).hexdigest(),
    )
    (out / "fit.json").write_text(json.dumps(info, indent=2) + "\n")
    print(info["sha256"], error)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("windows", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=7611)
    args = parser.parse_args()
    train(args.windows, args.out, args.steps, args.seed)
