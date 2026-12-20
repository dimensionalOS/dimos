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
from visual_models import PayloadPose, bottle_loss, grasp_loss, grid, layout_loss, spatial_loss


def test_layout_trains_missing_evidence_without_assigning_a_spurious_location(
    tmp_path: Path,
) -> None:
    path = tmp_path / "training.npz"
    np.savez(
        path,
        imgs=np.zeros((1, 16, 20, 4), dtype=np.uint8),
        labels=np.ones((1, 10, 2)),
        membership=[[0, 1, 2, 2, 2, 2]],
    )
    batch = samples("layout", [path])
    assert batch.state.shape == (1, 0)
    logits = torch.zeros((1, 16, 4, 5), requires_grad=True)
    torch.autograd.backward(layout_loss(logits, batch.target, grid(16, 20)))
    g = logits.grad
    assert g is not None
    assert g[0, 0, 0, 0] < g[0, 1, 0, 0]
    assert g[0, 3, 0, 0] < g[0, 2, 0, 0]
    assert (g[0, 4:6] > 0).all()
    assert torch.all(g[0, 4:6] == g[0, 4, 0, 0])


def test_shared_shape_decodes_both_wrists_and_preserves_distinct_origins() -> None:
    priors = torch.zeros(6, 6)
    priors[:, 0] = torch.arange(6)
    priors[:, 5] = 1
    net = PayloadPose(priors, torch.ones(6), paired_axes=True).eval()
    # Give each shape a known vertical residual and logit at the head.
    with torch.no_grad():
        readout = net.align[-1]
        assert isinstance(readout, torch.nn.Linear)
        readout.weight.zero_()
        heads = readout.bias.view(3, 7)
        heads.zero_()
        heads[:, 2] = torch.tensor([2, 4, 8])
        heads[:, 6] = torch.tensor([-1, 0, 1])
        heads[2, 3] = 1
        features = torch.cat([torch.eye(6), torch.zeros(6, 3)], dim=1)
        pose = net(torch.zeros(6, 3, 96, 128), features)
    torch.testing.assert_close(pose[:, 3:6].norm(dim=1), torch.ones(6))
    center = pose[:, :3] + pose[:, 3:6] * 82
    torch.testing.assert_close(center[:, 0], priors[:, 0])
    assert center[:, 2].tolist() == [84, 84, 86, 86, 90, 90]
    assert pose[:, 6].tolist() == [-1, -1, 0, 0, 1, 1]


def test_axis_loss_teaches_tilt_only_for_a_held_bottle() -> None:
    prediction = torch.zeros(2, 7, requires_grad=True)
    labels = torch.tensor([[10, 0, 0, 0, 0, 1, 0], [0, 0, 0, 0, 0, 1, 1]], dtype=torch.float32)
    torch.autograd.backward(bottle_loss(prediction, labels))
    assert prediction.grad is not None
    assert not prediction.grad[0, :6].any()
    assert prediction.grad[0, 6] > 0
    assert prediction.grad[1, 5] < 0
    assert prediction.grad[1, 6] < 0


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
