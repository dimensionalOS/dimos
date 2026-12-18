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


"""Learn metric wrist alignment from rendered RGB and roll/pitch. No simulator at inference."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np
import onnx
import onnxruntime as ort
import torch
from torch import Tensor, nn


class EyeInHand(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.visual = nn.Sequential(
            nn.Conv2d(3, 12, 5, 2, 2),
            nn.SiLU(),
            nn.Conv2d(12, 16, 5, 2, 2),
            nn.SiLU(),
            nn.Conv2d(16, 16, 3, 2, 1),
            nn.SiLU(),
            nn.Flatten(),
        )
        self.align = nn.Sequential(nn.Linear(16 * 8 * 10 + 2, 64), nn.SiLU(), nn.Linear(64, 2))

    def forward(self, rgb: Tensor, attitude: Tensor) -> Tensor:
        pixels = rgb.permute(0, 3, 1, 2).float() / 127.5 - 1
        output: Tensor = self.align(torch.cat([self.visual(pixels), attitude], 1))
        return output


def samples(path: Path) -> tuple[Tensor, Tensor, Tensor, Tensor, Tensor | None, list[str]]:
    """Keep splits at trajectory granularity, including every augmented view."""
    with np.load(path) as a:
        rgb = torch.from_numpy(a["rgb"])
        target = torch.from_numpy(a["target"].astype("f"))
        source = a["source"]
        if "split" in a:
            attitude = torch.from_numpy(((a["rpy"][:, :2] - [0, np.deg2rad(33)]) * 10).astype("f"))
            test_sources = a["split"] != "train"
            validation = test_sources[source]
            names = a["paths"][test_sources].tolist()
            # Balance each grasp phase across both hands. A stalled descent
            # otherwise overwhelms every close and insertion in the batch.
            groups = np.char.add(np.char.add(a["phase"], a["hand"].astype(str)), a["chamber"])
            _, membership, counts = np.unique(
                groups[~validation], return_inverse=True, return_counts=True
            )
            weights = torch.from_numpy(1 / np.sqrt(counts[membership])).float()
        else:
            attitude = torch.from_numpy(a["state"][:, :2])
            validation = source >= source.max() - 1
            names = a["paths"][-2:].tolist()
            weights = None
    return rgb, attitude, target, torch.from_numpy(validation), weights, names


def train(
    path: Path,
    output: Path,
    steps: int,
    seed: int,
    *,
    initial: Path | None = None,
    learning_rate: float = 0.002,
) -> None:
    torch.set_num_threads(3)
    torch.manual_seed(seed)
    rgb, attitude, target, validation, weights, names = samples(path)
    train_ids = torch.where(~validation)[0]
    net = EyeInHand()
    if initial is not None:
        # Resume the same architecture from its portable float graph.
        params = onnx.load(initial).graph.initializer
        net.load_state_dict(
            {p.name: torch.from_numpy(onnx.numpy_helper.to_array(p).copy()) for p in params}
        )
    optimizer = torch.optim.AdamW(net.parameters(), lr=learning_rate)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, steps)
    for step in range(steps):
        batch = (
            torch.randint(len(train_ids), (48,))
            if weights is None
            else torch.multinomial(weights, 48, replacement=True)
        )
        idx = train_ids[batch]
        image = rgb[idx].float()
        gain = 1 + 0.12 * torch.randn((len(idx), 1, 1, 3))
        bias = 9 * torch.randn((len(idx), 1, 1, 3))
        pred = net(
            (image * gain + bias).clamp(0, 255),
            attitude[idx] + 0.02 * torch.randn_like(attitude[idx]),
        )
        loss = nn.functional.smooth_l1_loss(pred, target[idx], beta=0.25)
        optimizer.zero_grad()
        loss.backward()  # type: ignore[no-untyped-call]
        optimizer.step()
        schedule.step()
        if step % 150 == 0:
            print(step, float(loss.detach()), flush=True)
    net.eval()
    torch.onnx.export(
        net,
        (rgb[:1], attitude[:1]),
        str(output),
        input_names=["rgb", "attitude"],
        output_names=["offset_cm"],
        dynamo=False,
        opset_version=17,
    )
    session = ort.InferenceSession(str(output), providers=["CPUExecutionProvider"])
    x = rgb[validation].numpy()

    def evaluate(frames: np.ndarray[Any, Any]) -> list[float]:
        pred = np.stack(
            [
                session.run(None, {"rgb": im[None], "attitude": a[None]})[0][0]
                for im, a in zip(frames, attitude[validation].numpy(), strict=True)
            ]
        )
        return [float(v) for v in np.abs(pred - target[validation].numpy()).mean(0) * 10]

    report = dict(
        seed=seed,
        steps=steps,
        initial=str(initial) if initial else None,
        learning_rate=learning_rate,
        train=len(train_ids),
        validation=len(x),
        held_traces=names,
        mae_mm=evaluate(x),
        shuffled_mm=evaluate(np.roll(x, len(x) // 2, axis=0)),
    )
    print(report)
    output.with_suffix(".json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("examples", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--steps", type=int, default=1250)
    p.add_argument("--seed", type=int, default=1453)
    p.add_argument("--initial", type=Path)
    p.add_argument("--learning-rate", type=float, default=0.002)
    args = p.parse_args()
    train(
        args.examples,
        args.output,
        args.steps,
        args.seed,
        initial=args.initial,
        learning_rate=args.learning_rate,
    )
