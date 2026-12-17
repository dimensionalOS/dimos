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

"""Learn progress, aperture, visual updates and recovery over a frozen visual pickup."""

from __future__ import annotations

import argparse
from pathlib import Path
import tempfile

import numpy as np
import onnx
from onnx import compose
import onnxruntime as ort
import torch
from torch import Tensor, nn


class Grasp(nn.Module):
    """Distill geometry and measured jaw feedback into a continuous grasp command."""

    def __init__(self) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(10, 48), nn.SiLU(), nn.Linear(48, 48), nn.SiLU(), nn.Linear(48, 3)
        )

    def forward(self, aim: Tensor, history: Tensor, grasp: Tensor) -> Tensor:
        p, aperture, shaft, effort, closing = grasp.unbind(1)
        previous = history[:, -1, -2:]
        delta = aim - previous
        features = torch.stack(
            (
                p,
                aperture,
                shaft / 5,
                effort,
                closing,
                history[:, -1, 6],
                delta[:, 0].abs(),
                delta[:, 1].abs(),
                previous[:, 0].abs(),
                previous[:, 1].abs(),
            ),
            1,
        )
        response = self.net(features)
        blend = response[:, :1].sigmoid() * (1 - closing[:, None])
        xy = previous + blend * delta
        speed = 1.15 * response[:, 1:2].tanh()
        opening = aperture[:, None] * response[:, 2:].sigmoid()
        return torch.cat((xy, speed, opening), dim=1)


def examples(root: Path) -> Tensor:
    records = []
    for p in sorted((root / "windows").glob("*.npz")):
        if p.stem.startswith(("practice", "shift", "round")):
            with np.load(p) as data:
                m = data["lower"]
                records.append(np.asarray(data["prop"][m], dtype="f"))
    return torch.from_numpy(np.concatenate(records))


def train(obs: Tensor, seed: int, steps: int, response: float) -> Grasp:
    torch.manual_seed(seed)
    policy = Grasp()
    optimizer = torch.optim.AdamW(policy.parameters(), lr=0.004)
    for _ in range(steps):
        n = 256
        h = obs[torch.randint(len(obs), (n,))].clone()
        p = torch.rand(n)
        closing = (torch.rand(n) < 0.27).float()
        # A smooth descent from the 180 mm pregrasp. Use measured sensor error
        # and earlier actions from individual training windows, never test poses.
        curve = p**3 * (10 + p * (-15 + 6 * p))
        h[:, 6] = (1 - curve) * 1.8 * (1 - closing) + 0.07 * torch.randn(n)
        h[:, -2:] += torch.randn(n, 2) * 0.28
        change = torch.randn(n, 2) * torch.rand(n, 1) * 2.1
        aim = h[:, -2:] + change
        aperture = 0.87 + 0.13 * torch.rand(n)
        shaft = 0.5 + torch.rand(n) * 4.9
        effort = torch.randn(n) * 0.32
        g = torch.stack((p, aperture, shaft, effort, closing), 1)
        # Tracking becomes ambiguous when the palm occludes the pump.
        # Fit an observation weight. A displaced bottle warrants withdrawing
        # along the current path until the new aim has caught up.
        visible = torch.sigmoid((h[:, 6] - 0.83) * 9)
        first = torch.exp(-p * 28)
        confidence = first + (1 - first) * visible
        update = confidence * (1 - closing)
        shift = torch.sqrt(change[:, 1] ** 2 + 0.32 * change[:, 0] ** 2)
        # Remaining lateral tolerance at the finger faces, in centimeters.
        slack = (
            0.0229 - 0.020 + 0.0445 / (322 * np.pi / 180) * (0.5 + aperture * 4.9) - 0.03355
        ) * 100
        missed = torch.sigmoid((shift - slack) * 9) * visible * (1 - torch.exp(-p * 16))
        speed = 1.0 - response * missed
        width = 0.944 + 0.055 * torch.sigmoid(6 * (shift - 0.5 * slack))
        # During closure a narrower-than-bottle gap signifies an empty pinch.
        # Open to reseat the pads while the bottle is still on the table.
        empty = torch.sigmoid((2.12 - shaft) * 9)
        desired = width * (1 - closing) + empty * closing
        y = policy(aim, torch.stack((h, h), 1), g)
        target = h[:, -2:] + change * update[:, None]
        loss = (
            (y[:, :2] - target).abs().mean()
            + ((y[:, 2] - speed).abs() * (1 - closing)).mean()
            + 4 * (y[:, 3] - aperture * desired).abs().mean()
        )
        optimizer.zero_grad()
        torch.autograd.backward(loss)
        optimizer.step()
    print("final imitation loss", loss.item())
    return policy.eval()


def export(actor: Grasp, source: Path, destination: Path) -> None:
    vision = onnx.load(source)
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "control.onnx"
        torch.onnx.export(
            actor,
            (torch.zeros(1, 2), torch.zeros(1, 2, 9), torch.zeros(1, 5)),
            str(path),
            input_names=["aim", "state", "grasp"],
            output_names=["command"],
            opset_version=18,
            dynamo=False,
        )
        head = onnx.load(path)
    head.ir_version = vision.ir_version
    head = compose.add_prefix(head, "grip/", rename_inputs=False, rename_outputs=False)
    # Share the two tracking samples with the perceptive encoder.
    for node in head.graph.node:
        for i, k in enumerate(node.input):
            if k == "state":
                node.input[i] = "history"
            if k == "aim":
                node.input[i] = "action"
    vision.graph.input.extend([v for v in head.graph.input if v.name == "grasp"])
    vision.graph.node.extend(head.graph.node)
    vision.graph.initializer.extend(head.graph.initializer)
    vision.graph.output.extend(head.graph.output)
    onnx.checker.check_model(vision)
    onnx.save(vision, destination)
    session = ort.InferenceSession(str(destination), providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(42)
    for _ in range(10):
        inputs = {
            name: rng.normal(size=shape).astype("f")
            for name, shape in {"depth": (1, 64, 64), "history": (1, 2, 9), "grasp": (1, 5)}.items()
        }
        first, actual = session.run(None, inputs)
        expected = actor(
            torch.from_numpy(first),
            torch.from_numpy(inputs["history"]),
            torch.from_numpy(inputs["grasp"]),
        )
        np.testing.assert_allclose(actual, expected.detach().numpy(), atol=2e-5)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("vision", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seed", type=int, default=12874)
    parser.add_argument("--steps", type=int, default=2200)
    parser.add_argument("--response", type=float, default=1.94)
    args = parser.parse_args()
    torch.set_num_threads(2)
    export(train(examples(args.root), args.seed, args.steps, args.response), args.vision, args.out)
