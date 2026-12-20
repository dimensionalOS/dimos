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

"""Compact estimators for metric landmarks and the pose of an object in a moving hand."""

from __future__ import annotations

import torch
from torch import Tensor, nn
from torch.nn import functional


def block(inputs: int, outputs: int, stride: int = 1) -> nn.Sequential:
    return nn.Sequential(
        nn.Conv2d(inputs, outputs, 3, stride, padding=1, bias=False),
        nn.BatchNorm2d(outputs),
        nn.SiLU(),
    )


class LandmarkMaps(nn.Module):
    """One spatial distribution per landmark. Fuse local edges with wider context."""

    uv: Tensor

    def __init__(self, count: int, rows: int, cols: int) -> None:
        super().__init__()
        self.fine = nn.Sequential(block(6, 16, 2), block(16, 24, 2), block(24, 24))
        self.near = nn.Sequential(block(24, 32, 2), block(32, 32))
        self.far = nn.Sequential(block(32, 48, 2), block(48, 48), block(48, 48))
        self.fuse = nn.Sequential(block(80, 40), block(40, 32))
        self.vote = nn.Sequential(block(56, 32), block(32, 24), nn.Conv2d(24, count, 1))
        y, x = torch.meshgrid(
            torch.linspace(-1, 1, rows), torch.linspace(-1, 1, cols), indexing="ij"
        )
        self.register_buffer("uv", torch.stack((x, y))[None])

    def forward(self, image: Tensor) -> Tensor:
        a = self.fine(torch.cat((image, self.uv.expand(image.shape[0], -1, -1, -1)), 1))
        b = self.near(a)
        c = self.far(b)
        fused = self.fuse(
            torch.cat(
                (
                    b,
                    functional.interpolate(c, scale_factor=2, mode="bilinear", align_corners=False),
                ),
                1,
            )
        )
        logits: Tensor = self.vote(
            torch.cat(
                (
                    a,
                    functional.interpolate(
                        fused, scale_factor=2, mode="bilinear", align_corners=False
                    ),
                ),
                1,
            )
        )
        return logits


def grid(rows: int, cols: int, stride: int = 4) -> Tensor:
    """Input pixels at the sampling locations of the final convolution."""
    y, x = torch.meshgrid(torch.arange(rows // stride), torch.arange(cols // stride), indexing="ij")
    return (torch.stack([x, y], dim=-1).float() * stride).reshape(-1, 2)


def spatial_loss(logits: Tensor, uv: Tensor, pixels: Tensor, sigma: float = 3.35) -> Tensor:
    squared = (pixels[None, None] - uv[:, :, None, :]).square().sum(-1)
    target = torch.softmax(-squared / (2 * sigma**2), dim=-1)
    return -(target * functional.log_softmax(logits.flatten(2), dim=-1)).sum(-1).mean()


class PayloadPose(nn.Module):
    """Predict wrist-relative base, up vector and logit of a bilateral grasp.

    State contains a categorical target followed by the gravity direction in
    the wrist frame. Pose is a residual from the training medians for that target.
    """

    mean: Tensor
    scale: Tensor

    def __init__(self, prior: Tensor, scale: Tensor) -> None:
        super().__init__()
        self.count = prior.shape[0]
        self.register_buffer("mean", prior)
        self.register_buffer("scale", scale)
        self.visual = nn.Sequential(
            block(3, 16, 2),
            block(16, 24, 2),
            block(24, 32, 2),
            block(32, 32),
            block(32, 40, 2),
            block(40, 40),
        )
        self.align = nn.Sequential(
            nn.Linear(6 * 8 * 40 + self.count + 3, 120), nn.SiLU(), nn.Linear(120, 7)
        )

    def forward(self, image: Tensor, state: Tensor) -> Tensor:
        features = self.visual(image.contiguous()).contiguous().flatten(1)
        output = self.align(torch.cat([features, state], -1))
        pose = state[:, : self.count] @ self.mean + self.scale * output[:, :6]
        return torch.cat([pose, output[:, 6:]], -1)


def grasp_loss(output: Tensor, labels: Tensor, scale: Tensor) -> Tensor:
    """A missing payload only supervises contact. Its location is undefined."""
    mask = labels[:, 6]
    pose = functional.smooth_l1_loss(
        (output[:, :6] - labels[:, :6]) / scale,
        torch.zeros_like(labels[:, :6]),
        beta=0.18,
        reduction="none",
    )
    contact = functional.binary_cross_entropy_with_logits(output[:, 6], mask)
    return (pose * mask[:, None]).mean() + 0.17 * contact
