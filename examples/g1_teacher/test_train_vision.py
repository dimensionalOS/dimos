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

"""Behavior at the boundary between teacher labels and observable inputs."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import torch
from train_vision import POSE_SCALE, errors, samples, split_paths
from visual_models import grasp_loss, grid, spatial_loss


def test_empty_hand_trains_contact_without_chasing_a_dropped_object() -> None:
    output = torch.zeros(2, 7, requires_grad=True)
    labels = torch.tensor(
        [[113.0, 33.0, -10.0, 1.0, 0.0, 0.0, 0.0], [8.0, 3.0, -9.0, 1.0, 0.0, 0.0, 1.0]]
    )
    torch.autograd.backward(grasp_loss(output, labels, torch.tensor(POSE_SCALE)))
    assert output.grad is not None
    assert output.grad[0, 6] > 0 and output.grad[1, 6] < 0
    assert not output.grad[0, :6].any() and output.grad[1, :6].abs().sum() > 0


def test_metric_peaks_are_in_input_pixel_order() -> None:
    logits = torch.zeros(1, 1, 4, 8)
    logits[0, 0, 1, 6] = 30
    uv = torch.tensor([[[24.0, 4.0]]])
    positions = grid(16, 32)
    assert spatial_loss(logits, uv, positions) < spatial_loss(logits, uv.flip(-1), positions)
    assert positions[logits.flatten().argmax()].tolist() == [24.0, 4.0]


def test_simulator_can_change_contact_label_without_changing_wrist_inputs(tmp_path: Path) -> None:
    for folder in ("wrist", "contact"):
        (tmp_path / folder).mkdir()
    path = tmp_path / "wrist" / "start.npz"
    np.savez(
        path,
        imgs=np.zeros((1, 96, 128, 3), np.uint8),
        ticks=[[2, 123]],
        labels=np.ones((1, 7)),
        gravity=[[0, 0, 1]],
    )
    contact = tmp_path / "contact" / path.name
    np.savez(contact, contact=[[True, False]])
    miss = samples("wrist", [path])
    np.savez(contact, contact=[[True, True]])
    hit = samples("wrist", [path])
    assert torch.equal(miss.image, hit.image) and torch.equal(miss.state, hit.state)
    assert miss.target[0, 6] == 0 and hit.target[0, 6] == 1
    assert errors("wrist", miss.target, hit, grid(96, 128))["missed"] == 1


def test_alternate_rollouts_of_one_start_cannot_cross_the_validation_split() -> None:
    with pytest.raises(ValueError, match="case00"):
        split_paths([Path("case00-s3a0.npz")], [Path("case00-s4a1.npz")])
