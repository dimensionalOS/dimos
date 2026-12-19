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


"""Supervised training on unordered object centers and per-object attributes."""

from pathlib import Path

import numpy as np
from numpy.typing import NDArray
import onnx
import torch
from torch import Tensor, nn
import torch.nn.functional as functional

STEP = 0.01
PITCH = STEP / 2


class CenterNet(nn.Module):
    """Dense class logits, sub-grid center offsets and aligned attribute channels."""

    def __init__(self, classes: int, attributes: int) -> None:
        super().__init__()
        self.classes = classes + 1
        self.body = nn.Sequential(
            nn.Conv2d(6, 32, 4, 2, 1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(),
            *[
                layer
                for _ in range(7)
                for layer in (
                    nn.Conv2d(32, 32, 3, padding=1, bias=False),
                    nn.BatchNorm2d(32),
                    nn.ReLU(),
                )
            ],
            nn.Conv2d(32, self.classes + 2 + attributes, 1),
        )

    def forward(self, surface: Tensor) -> tuple[Tensor, Tensor]:
        y = self.body(surface)
        return y[:, : self.classes], y[:, self.classes :]


def encode(
    shape: tuple[int, int],
    xy: NDArray[np.float32],
    labels: NDArray[np.int64],
    attributes: NDArray[np.float32],
) -> NDArray[np.float32]:
    """Assign the closest center to each cell in a disk around it. XY in output cell units."""
    h, w = shape
    grid = np.zeros((3 + attributes.shape[1], h, w), np.float32)
    error = np.full((h, w), np.inf)
    for position, label, attr in zip(xy, labels, attributes, strict=True):
        a, b = np.floor(position).astype(int)
        if not (0 <= a < h and 0 <= b < w):
            continue
        i, j = np.mgrid[max(a - 2, 0) : min(a + 3, h), max(b - 2, 0) : min(b + 3, w)]
        dx, dy = position[0] - (i + 0.5), position[1] - (j + 0.5)
        r2 = dx * dx + dy * dy
        keep = (r2 <= 1.55**2) & (r2 < error[i, j])
        x, y = i[keep], j[keep]
        error[x, y] = r2[keep]
        grid[0, x, y] = label
        grid[1, x, y] = dx[keep]
        grid[2, x, y] = dy[keep]
        grid[3:, x, y] = attr[:, None]
    return grid


def objective(model: CenterNet, image: Tensor, target: Tensor) -> Tensor:
    logits, votes = model(image)
    label = target[:, 0].long()
    ce = functional.cross_entropy(logits, label, reduction="none")
    valid = (label > 0).float()
    classification = ce * (1 - torch.exp(-ce)).square()
    regression = functional.smooth_l1_loss(votes, target[:, 1:], reduction="none", beta=0.15)
    score = regression[:, :2].mean(1)
    if regression.shape[1] > 2:
        score = score + 0.3 * regression[:, 2:].mean(1)
    return (classification + score * valid).sum() / valid.sum().clamp(min=1)


def export(model: CenterNet, destination: Path) -> None:
    net = model.eval().cpu()
    torch.onnx.export(
        net,
        (torch.zeros(1, 6, 64, 64),),
        str(destination),
        input_names=["surface"],
        output_names=["logits", "offsets"],
        dynamic_axes={
            "surface": {2: "nx", 3: "ny"},
            "logits": {2: "x", 3: "y"},
            "offsets": {2: "x", 3: "y"},
        },
        opset_version=17,
        dynamo=False,
    )
    graph = onnx.load(str(destination))
    onnx.helper.set_model_props(graph, {"pixel_m": str(PITCH), "stride": "2"})
    onnx.checker.check_model(graph)
    onnx.save(graph, str(destination))
