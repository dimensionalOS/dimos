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

"""Local contact model for the closed loop (arm, frozen SONIC, two pads and bottle)."""

from __future__ import annotations

from contact import ContactField
from dexify.core.rotations import axis_angle_to_mat
import torch
from torch import Tensor, nn

from dimos.robot.unitree.g1.pickup_observation import PITCH


def rotate(xyz: Tensor) -> Tensor:
    axes = torch.eye(3)
    r, p, y = xyz.unbind(-1)
    rotation: Tensor = (
        axis_angle_to_mat(axes[2], y)
        @ axis_angle_to_mat(axes[1], p)
        @ axis_angle_to_mat(axes[0], r)
    )
    return rotation


def geometry(field: ContactField, state: Tensor) -> Tensor:
    """Palm and six inner-face probes. The static bench is a horizontal plane."""
    w = rotate(state[:, 3:6] * 0.1 + state.new_tensor([0, PITCH, 0]))
    center = state[:, :3] * 0.01 + state.new_tensor([0, 0, 0.093])
    gap = state[:, 6] * 0.01
    offsets = state.new_tensor(
        [
            [-0.030, -1, 0],
            [0, -1, 0],
            [0.025, -1, 0],
            [-0.030, 1, 0],
            [0, 1, 0],
            [0.025, 1, 0],
            [-0.056, 0, 0],
        ]
    )
    scale = torch.stack((torch.ones_like(gap), gap, torch.ones_like(gap)), dim=1)
    probes = (offsets * scale[:, None]) @ w.transpose(1, 2) + center[:, None]
    obj = rotate(state[:, 10:13] * 0.1)
    sdf = field(probes, state[:, 7:10] * 0.01, obj)
    surface = (sdf[..., 0] * 25).clamp(-1, 1)
    normals = sdf[..., 1:] @ obj.transpose(1, 2) @ w
    corners = state.new_tensor(
        [[x, y, 0] for x in (-0.03355, 0.03355) for y in (-0.03355, 0.03355)]
    )
    bottom = state[:, 9:10] * 0.01 + obj[:, 2] @ corners.T
    support = torch.cat((probes[..., 2], bottom), dim=1)
    return torch.cat((surface, normals.flatten(1), (support * 25).clamp(-1, 1)), dim=1)


class Step(nn.Module):
    """Predict motion over one camera period conditioned on the nominal reference change.

    The first six state channels describe the pad center and orientation.
    Channel 6 is the jaw half-gap. The last six track the free object.
    Coordinates are cm and tenths of a radian relative to the initial bottle.
    """

    scale: Tensor

    def __init__(self, field: ContactField) -> None:
        super().__init__()
        self.field = field
        self.net = nn.Sequential(
            nn.Linear(13 + 9 + 2 + 4 + 39, 128),
            nn.SiLU(),
            nn.Linear(128, 128),
            nn.SiLU(),
            nn.Linear(128, 15),
        )
        self.register_buffer(
            "scale",
            torch.tensor([2.0, 2.0, 12.0, 1.0, 1.0, 1.0, 4.0, 2.0, 2.0, 12.0, 3.0, 3.0, 3.0]),
        )

    def forward(
        self, state: Tensor, prop: Tensor, action: Tensor, plan: Tensor
    ) -> tuple[Tensor, Tensor]:
        contact = geometry(self.field, state)
        features = torch.cat((state / self.scale, prop, action, plan, contact), dim=1)
        delta = self.net(features)
        # Work in the frame translating with the reference. The driven jaws
        # and reference are exogenous, the object moves freely under contact.
        hand = state[:, :3] + plan[:, :3] + delta[:, :3]
        angle = state[:, 3:6] + delta[:, 3:6]
        gap = state[:, 6:7] + plan[:, 3:]
        obj = state[:, 7:13] + delta[:, 6:12]
        err = prop[:, :3] - delta[:, :3] + delta[:, 12:15]
        new_state = torch.cat((hand, angle, gap, obj), dim=1)
        new_prop = torch.cat((err, angle, hand[:, 2:3] * 0.1, action), dim=1)
        return new_state, new_prop
