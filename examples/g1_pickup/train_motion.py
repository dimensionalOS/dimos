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
from time import perf_counter
from typing import Any

import numpy as np
import torch
from torch import Tensor
from visual_mimic import FitState, SensorPolicy, export, paired_policy, train_sequences

from dimos.autoresearch.sequence import ResponseModel, aggregate_episodes, fit_response, windows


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
            candidates = windows(r["attempt"], r["tick"], horizon, 10)
            # Sample matched pools without deleting observations from the trace.
            if "window_start" in z:
                candidates = candidates[z["window_start"][candidates[:, 0]]]
        indices.append(candidates + offset)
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


def train(
    source: Path,
    out: Path,
    steps: int,
    seed: int,
    *,
    append: tuple[Path, ...] = (),
    validation_group: str | None = None,
    decay_steps: int | None = None,
    resume: Path | None = None,
    threads: int = 3,
) -> None:
    """Fit through an absolute update count, optionally extending an earlier fit."""
    started = perf_counter()
    torch.set_num_threads(threads)
    torch.manual_seed(seed)
    previous: dict[str, Any] = {}
    if resume is not None:
        previous = json.loads((resume / "fit.json").read_text())
        if steps <= previous["steps"] or out.resolve() == resume.resolve():
            raise ValueError("Continue to a later step in a new output directory")
        if seed != previous["seed"]:
            raise ValueError("Use the original seed to continue this fit")
        validation_group = previous["validation_group"]
        decay_steps = previous["decay_steps"]
    if decay_steps is None:
        decay_steps = steps
    paths: dict[str, Path] = {}
    groups: dict[str, str] = {}
    files: dict[str, str] = {}
    for folder in (source, *append):
        for path in sorted(folder.glob("*.npz")):
            if path.name in paths:
                raise ValueError(f"Episode names must be unique: {path.name}")
            paths[path.name] = path
            with np.load(path) as a:
                groups[path.name] = str(a["group"])
            files[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
        # A new collection must never choose the diagnostic split.
        if validation_group is None:
            validation_group = min(groups.values())
    order = aggregate_episodes(files, previous.get("files", {}))
    train_files = [paths[k] for k in order if groups[k] != validation_group]
    valid_files = [paths[k] for k in order if groups[k] == validation_group]
    tr = data(train_files, 5)
    val = data(valid_files, 5)
    out.mkdir(parents=True, exist_ok=True)
    print(
        "Train/diagnostic",
        len(tr["image"]),
        len(val["image"]),
        len(groups),
        validation_group,
        flush=True,
    )
    actor = paired_policy(
        tuple(tr["image"].shape[1:]),
        tr["history"].shape[-1],
        tr["privileged"].shape[1],
        tr["command"].shape[1],
        tr["history"].shape[1],
    )
    world = ResponseModel(tr["state"].shape[1], tr["inputs"].shape[1])
    state: FitState | None = None
    if resume is None:
        fit_response(
            world, tr["state"], tr["inputs"], tr["windows"][:, :4], steps=1800, batch=128, seed=seed
        )
    else:
        actor.load_state_dict(torch.load(resume / "paired.pt", weights_only=True))
        world.load_state_dict(torch.load(resume / "response.pt", weights_only=True))
        world.eval().requires_grad_(False)
        state = torch.load(resume / "optimizer.pt", weights_only=True)
    response = response_errors(world, val)
    print("response", response, flush=True)
    torch.save(world.state_dict(), out / "response.pt")
    policy_start = perf_counter()
    losses, checkpoint = train_sequences(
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
        decay_steps=decay_steps,
        resume=state,
    )
    policy_seconds = perf_counter() - policy_start
    torch.save(checkpoint, out / "optimizer.pt")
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
        loss=previous.get("loss", []) + losses,
        decay_steps=decay_steps,
        parent_sha256=previous.get("sha256"),
        threads=threads,
        updates=steps - previous.get("steps", 0),
        window_draws=16 * steps,
        policy_seconds=policy_seconds,
        elapsed_seconds=perf_counter() - started,
        fit_frames=len(tr["history"]),
        supervised_frames=int(tr["windows"][:, 1:].unique().numel()),
        windows=len(tr["windows"]),
        response=response,
        validation=validation,
        hands=np.bincount(tr["hand"]).tolist(),
        validation_group=validation_group,
        counts={str(p): int(sum(tr["phase"] == p)) for p in np.unique(tr["phase"])},
        fit=[p.name for p in train_files],
        held=[p.name for p in valid_files],
        files={name: files[name] for name in order},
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
    parser.add_argument(
        "--append",
        type=Path,
        action="append",
        default=[],
        help="Additional training directory. Include all earlier rounds.",
    )
    parser.add_argument(
        "--resume",
        type=Path,
        help="Parent fit directory. --steps counts updates including the parent.",
    )
    parser.add_argument(
        "--decay-steps", type=int, help="First fit only. Hold 1e-4 after this cosine schedule."
    )
    parser.add_argument(
        "--validation-group", help="Hold out all episodes sharing this initial-state hash."
    )
    parser.add_argument("--threads", type=int, default=3)
    args = parser.parse_args()
    train(
        args.windows,
        args.out,
        args.steps,
        args.seed,
        append=tuple(args.append),
        resume=args.resume,
        decay_steps=args.decay_steps,
        validation_group=args.validation_group,
        threads=args.threads,
    )
