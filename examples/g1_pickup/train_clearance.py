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

"""Train a camera-conditioned residual while keeping the installed motion actor frozen."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import onnxruntime as ort
import torch
from torch import Tensor, nn
from visual_mimic import SensorPolicy, paired_policy, train_sequences

from dimos.autoresearch.sequence import windows


def dataset(files: list[Path]) -> dict[str, Any]:
    rows = []
    for p in files:
        with np.load(p) as x:
            row = {
                k: x[k]
                for k in (
                    "history",
                    "image",
                    "privileged",
                    "target",
                    "hand",
                    "phase",
                    "late",
                    "tick",
                    "attempt",
                )
            }
            row["attempt"] = np.unique(row["attempt"], return_inverse=True)[1]
            rows.append(row)
    starts = np.cumsum([0] + [int(r["attempt"].max()) + 1 for r in rows])
    for n, r in enumerate(rows):
        r["attempt"] += starts[n]
    data: dict[str, Any] = {k: np.concatenate([r[k] for r in rows]) for k in rows[0]}
    samples = windows(data["attempt"], data["tick"], 5, 10)
    samples = samples[data["late"][samples[:, 0]]]
    for k in ("history", "image", "target", "privileged"):
        data[k] = torch.from_numpy(data[k].astype(np.float32))
    data["windows"] = torch.from_numpy(samples)
    return data


class Residual(nn.Module):
    """Choose the specialist from observed approach geometry. Both branches use sensor inputs."""

    def __init__(
        self, base: nn.Module, specialist: nn.Module, router: nn.Module, gain: float
    ) -> None:
        super().__init__()
        self.base = base
        self.specialist = specialist
        self.router = router
        self.gain = gain

    def forward(self, depth: Tensor, history: Tensor) -> Tensor:
        action = self.base(depth, history)
        update = self.specialist(depth, history)
        selected = self.router(history[:, -1, 9:16]) > 0
        # The registered action channels are XYZ, roll/pitch, torso and jaw.
        # Preserve the learned transit and keep the torso out of this fine-tune.
        phase = history[:, -1, :9]
        active = phase[:, 1:3].sum(1, keepdim=True) + phase[:, 4:].sum(1, keepdim=True)
        place = phase[:, 4:7].sum(1, keepdim=True)
        opening = phase[:, 6:8].sum(1, keepdim=True)
        mask = torch.cat(
            (active, active, active, place, place, torch.zeros_like(active), opening), dim=1
        )
        return torch.where(selected, action + self.gain * mask * update, action)


def route(data: dict[str, Any]) -> nn.Module:
    net = nn.Sequential(nn.Linear(7, 32), nn.Tanh(), nn.Linear(32, 16), nn.Tanh(), nn.Linear(16, 1))
    optim = torch.optim.AdamW(net.parameters(), lr=0.01)
    x = data["history"][:, -1, 9:16]
    y = torch.from_numpy(data["late"].astype(np.float32))[:, None]
    for _ in range(1200):
        i = torch.randint(len(y), (256,))
        loss = nn.functional.binary_cross_entropy_with_logits(net(x[i]), y[i])
        optim.zero_grad(set_to_none=True)
        torch.autograd.backward(loss)
        optim.step()
    return net.eval()


def balanced(data: dict[str, Any]) -> Tensor:
    indices = data["windows"]
    side = data["hand"][indices[:, -1].numpy()]
    per_hand = [indices[side == i] for i in range(2)]
    size = max(map(len, per_hand))
    return torch.cat([x[torch.arange(size) % len(x)] for x in per_hand])


@torch.no_grad()
def evaluate(actor: Residual, data: dict[str, Any]) -> dict[str, Any]:
    h, im = data["history"], data["image"]
    late = data["late"]
    predicted = actor.router(h[:, -1, 9:16]).numpy().ravel() > 0

    def predict(images: Tensor) -> Tensor:
        return torch.cat(
            [actor.specialist(images[i : i + 128], h[i : i + 128]) for i in range(0, len(h), 128)]
        )

    delta = predict(im)
    shuffled = predict(im[torch.randperm(len(im))])
    truth = data["target"]
    report = {}
    for phase in sorted(set(data["phase"])):
        ix = late & (data["phase"] == phase)
        report[str(phase)] = {
            "n": int(ix.sum()),
            "unchanged_mae": float(truth[ix].abs().mean()),
            "fit_mae": float((delta[ix] - truth[ix]).abs().mean()),
            "shuffled_mae": float((shuffled[ix] - truth[ix]).abs().mean()),
        }
    return dict(
        early=int((~late).sum()),
        early_selected=int((predicted & ~late).sum()),
        late=int(late.sum()),
        late_selected=int((predicted & late).sum()),
        phases=report,
    )


def train(dataset_dir: Path, base: Path, out: Path, steps: int, seed: int) -> None:
    start = perf_counter()
    torch.manual_seed(seed)
    torch.set_num_threads(3)
    files = sorted(dataset_dir.glob("*.npz"))
    groups = {}
    for p in files:
        with np.load(p) as x:
            groups[p] = str(x["group"])
    held = {g for g in groups.values() if int(g[:8], 16) % 5 == 0}
    train_data = dataset([p for p in files if groups[p] not in held])
    validation = dataset([p for p in files if groups[p] in held])
    out.mkdir(parents=True, exist_ok=True)
    static = paired_policy((30, 40), 25, 12, 7, 3)
    static.load_state_dict(torch.load(base, weights_only=True, map_location="cpu"))
    static.eval().requires_grad_(False)
    router = route(train_data)
    model = paired_policy((30, 40), 25, 12, 7, 3)
    indices = balanced(train_data)
    print("Training windows", len(indices), "diagnostic", len(validation["windows"]), flush=True)
    losses, _ = train_sequences(
        model,
        train_data["privileged"],
        train_data["image"],
        train_data["history"],
        train_data["target"],
        indices,
        steps=steps,
        batch=16,
        retention=0.8**10,
        seed=seed,
        objective=lambda ix, u: u.new_zeros(()),
        decay_steps=steps,
    )
    torch.save(model.state_dict(), out / "specialist.pt")
    torch.save(router.state_dict(), out / "router.pt")
    actor = Residual(SensorPolicy(static), SensorPolicy(model), router, 1.0).eval()
    report = dict(
        steps=steps,
        seed=seed,
        loss=losses,
        base=hashlib.sha256(base.read_bytes()).hexdigest(),
        validation_groups=sorted(held),
        files={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        seconds=perf_counter() - start,
    )
    for name, rows in [("train", train_data), ("validation", validation)]:
        report[name] = evaluate(actor, rows)
        print(name, report[name], flush=True)
    image = validation["image"]
    history = validation["history"]
    for gain in (0.5, 1.0):
        actor.gain = gain
        dest = out / f"motion-{gain}.onnx"
        torch.onnx.export(
            actor,
            (image[:1], history[:1]),
            str(dest),
            input_names=["depth", "history"],
            output_names=["action"],
            opset_version=18,
            dynamo=False,
        )
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        session = ort.InferenceSession(
            str(dest), sess_options=opts, providers=["CPUExecutionProvider"]
        )
        ids = torch.linspace(0, len(history) - 1, 128).long()
        values = np.concatenate(
            [
                session.run(
                    ["action"],
                    dict(depth=image[i : i + 1].numpy(), history=history[i : i + 1].numpy()),
                )[0]
                for i in ids
            ]
        )
        with torch.no_grad():
            reference = actor(image[ids], history[ids]).numpy()
        np.testing.assert_allclose(values, reference, atol=2e-5, rtol=2e-5)
        report[dest.name] = dict(
            sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),
            max_error=float(np.max(np.abs(values - reference))),
        )
    report["total_seconds"] = perf_counter() - start
    (out / "fit.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("examples", type=Path)
    p.add_argument("base", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--steps", type=int, default=3000)
    p.add_argument("--seed", type=int, default=9217)
    args = p.parse_args()
    train(args.examples, args.base, args.out, args.steps, args.seed)
