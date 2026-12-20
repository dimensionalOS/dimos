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


def layout_loss(logits: Tensor, target: Tensor, pixels: Tensor) -> Tensor:
    """Supervise loose and in-tote location maps plus four rim corners.

    Each base has two spatial distributions and a third, positionless
    possibility for a base above the work surface or outside the image.
    The third logit is fixed at zero so the model learns the evidence for
    each of the two observable states relative to it.
    """
    count = target.shape[1] - 4
    kind = target[:, :count, 2].long()
    maps = logits[:, :-4].reshape(len(logits), count, 2, -1)
    evidence = maps.logsumexp(dim=-1)
    modes = torch.cat((evidence, torch.zeros_like(evidence[:, :, :1])), dim=-1)
    score = functional.cross_entropy(modes.flatten(0, 1), kind.flatten())
    active = (kind != 2).float()
    selected = torch.where((kind == 1)[:, :, None], maps[:, :, 1], maps[:, :, 0])
    diff = (pixels[None, None] - target[:, :count, None, :2]).square().sum(-1)
    heat = functional.softmax(-diff / (2 * 3.35**2), dim=-1)
    spatial = -(heat * functional.log_softmax(selected, dim=-1)).sum(-1)
    rim = spatial_loss(logits[:, -4:], target[:, -4:, :2], pixels)
    return (spatial * active).sum() / active.sum().clamp_min(1) + 0.44 * score + 0.35 * rim


class PayloadPose(nn.Module):
    """Predict wrist-relative base, up vector and logit of a bilateral grasp.

    State contains a categorical target followed by the gravity direction in
    the wrist frame. Pose is a residual from the training medians for that target.
    """

    mean: Tensor
    scale: Tensor

    def __init__(self, prior: Tensor, scale: Tensor, *, paired_axes: bool = False) -> None:
        super().__init__()
        self.count = prior.shape[0]
        self.paired_axes = paired_axes
        self.register_buffer("mean", prior)
        self.register_buffer("scale", scale)
        first, mid, last, hidden = (20, 36, 48, 160) if paired_axes else (16, 32, 40, 120)
        heads = self.count // 2 if paired_axes else 1
        self.visual = nn.Sequential(
            block(3, first, 2),
            block(first, 24, 2),
            block(24, mid, 2),
            block(mid, mid),
            block(mid, last, 2),
            block(last, last),
        )
        self.align = nn.Sequential(
            nn.Linear(6 * 8 * last + self.count + 3, hidden),
            nn.SiLU(),
            nn.Linear(hidden, 7 * heads),
        )

    def forward(self, image: Tensor, state: Tensor) -> Tensor:
        features = self.visual(image.contiguous()).contiguous().flatten(1)
        output = self.align(torch.cat([features, state], -1))
        identity = state[:, : self.count]
        prior = identity @ self.mean
        if self.paired_axes:
            # One head per bottle shape. The two instances in each pair
            # share that head but keep their own wrist-relative prior.
            weights = identity.reshape(-1, self.count // 2, 2).sum(2, keepdim=True)
            output = (output.reshape(-1, self.count // 2, 7) * weights).sum(1)
            delta = output[:, :6] * self.scale
            axis = functional.normalize(prior[:, 3:6] + delta[:, 3:6], dim=1)
            # Predict translation at mid-height, where the fingers grip.
            # Recover the base of a 164 mm pump for the common controller.
            center = prior[:, :3] + 82 * prior[:, 3:6] + delta[:, :3]
            return torch.cat([center - 82 * axis, axis, output[:, 6:]], -1)
        pose = prior + self.scale * output[:, :6]
        return torch.cat([pose, output[:, 6:]], -1)


def bottle_loss(output: Tensor, labels: Tensor) -> Tensor:
    """Supervise physical locations at the base, chamber and cap, in mm."""
    base = output[:, :3] - labels[:, :3]
    axis = output[:, 3:6] - labels[:, 3:6]
    points = torch.cat([base, base + 85 * axis, base + 137 * axis], dim=1) / 25
    error = functional.smooth_l1_loss(points, torch.zeros_like(points), beta=0.09, reduction="none")
    held = labels[:, 6]
    contact = functional.binary_cross_entropy_with_logits(output[:, 6], held)
    return (error * held[:, None]).mean() + 0.135 * contact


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
