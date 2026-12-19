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

"""SuperVisualMimic's paired encoders, latent training and sensor-only ONNX export.

The upstream terrain task imports mjlab. Only its tensor model is needed for
other skills. Inputs, actuation units, demonstrations and rewards belong to the task.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any, TypedDict, cast

import numpy as np
import onnxruntime as ort
from supervisualmimic.models import DepthEncoder, MultiEncoderAE
from tensordict import TensorDict
import torch
from torch import Tensor, nn

from dimos.autoresearch.sequence import filter_commands

if TYPE_CHECKING:
    from supervisualmimic.tasks.task_spec import TaskSpec


@dataclass(frozen=True)
class Goal:
    """Model-facing fields of upstream TaskSpec, without a terrain simulator."""

    name: str
    goal_dim: int
    build_encoder: Callable[..., nn.Module] | None = None
    normalize_goal: bool = False


def paired_policy(
    shape: tuple[int, int], inputs: int, privileged: int, outputs: int, history: int
) -> MultiEncoderAE:
    def camera(obs: int, length: int, hidden: tuple[int, ...], latent: int) -> DepthEncoder:
        return DepthEncoder(shape, 0, obs, length, hidden, latent, feature_dim=64)

    return MultiEncoderAE(
        obs_dim=inputs,
        action_dim=outputs,
        # The two tensor slots use the model-facing subset of TaskSpec.
        # Importing terrain TaskSpec at runtime also registers an mjlab environment.
        task_specs=cast(
            "list[TaskSpec]",
            [Goal("reference", privileged), Goal("camera", shape[0] * shape[1], camera)],
        ),
        slot_mix={"reference": 0.5, "camera": 0.5},
        latent_dim=24,
        hidden_dims=(128, 96),
        latent_bc_weight=1.0,
        history_length=history,
    )


def predict(
    model: MultiEncoderAE, reference: Tensor, view: Tensor, history: Tensor
) -> tuple[Tensor, Tensor]:
    """Route the first half to the privileged encoder and second half to vision."""
    obs = TensorDict(
        dict(history=history, goal_reference=reference, goal_camera=view.flatten(1)),
        batch_size=[len(view)],
        device=view.device,
    )
    action = model(obs)
    return action, model.auxiliary_loss().mean()


class SensorPolicy(nn.Module):
    """Just the observable branch and shared decoder. No reference or world inputs."""

    def __init__(self, model: MultiEncoderAE) -> None:
        super().__init__()
        self.norm = model.obs_normalizer
        self.camera = model.encoders["camera"]
        self.decoder = model.decoder

    def forward(self, depth: Tensor, history: Tensor) -> Tensor:
        h = self.norm(history)
        z = self.camera(depth.flatten(1), h).tanh()
        result: Tensor = self.decoder(torch.cat([z, h.flatten(1)], dim=1))
        return result


def export(model: MultiEncoderAE, path: Path, view: Tensor, history: Tensor) -> float:
    """Check that the sensor actor survives export on actual replay samples."""
    actor = SensorPolicy(model).eval()
    with torch.no_grad():
        target = actor(view, history).numpy()
    torch.onnx.export(
        actor,
        (view[:1], history[:1]),
        str(path),
        input_names=["depth", "history"],
        output_names=["action"],
        dynamo=False,
        opset_version=18,
    )
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    runtime = ort.InferenceSession(
        str(path), sess_options=options, providers=["CPUExecutionProvider"]
    )
    measured = np.concatenate(
        [
            runtime.run(None, {"depth": v[None].numpy(), "history": h[None].numpy()})[0]
            for v, h in zip(view, history, strict=True)
        ]
    )
    np.testing.assert_allclose(measured, target, atol=2e-5, rtol=2e-5)
    return float(np.abs(measured - target).max())


class FitState(TypedDict):
    """Continuation state at the boundary between two rounds of imitation."""

    steps: int
    optimizer: dict[str, Any]
    schedule: dict[str, Any]
    sampler: Tensor
    rng: Tensor


def train_sequences(
    model: MultiEncoderAE,
    reference: Tensor,
    view: Tensor,
    history: Tensor,
    commands: Tensor,
    windows: Tensor,
    *,
    steps: int,
    batch: int,
    retention: float,
    seed: int,
    objective: Callable[[Tensor, Tensor], Tensor],
    decay_steps: int,
    resume: FitState | None = None,
) -> tuple[list[float], FitState]:
    """Distill paired visual commands through a first-order command filter.

    Each row of windows indexes consecutive exposures in one demonstration.
    The two routes always train on the same sequences. The command filter is
    unrolled in time, so later targets supervise earlier requests. Frames
    themselves are recorded, not a learned simulation of image formation.

    Steps count optimizer updates across all rounds. New demonstrations
    extend the window pool. The original observation normalization and
    cosine schedule stay fixed when the pool grows.
    """
    generator = torch.Generator().manual_seed(seed)
    model.train()
    optimizer = torch.optim.AdamW(model.parameters(), lr=1e-3)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, decay_steps, eta_min=1e-4)
    start = 0
    if resume is None:
        model.obs_normalizer.update(history[:, -1])
    else:
        start = resume["steps"]
        optimizer.load_state_dict(resume["optimizer"])
        schedule.load_state_dict(resume["schedule"])
        generator.set_state(resume["sampler"])
        torch.set_rng_state(resume["rng"])
    horizon = windows.shape[1]
    losses = []
    for i in range(start, steps):
        rows = torch.randint(len(windows), (batch,), generator=generator)
        selected = windows[rows].repeat(2, 1)
        index = selected.flatten()
        y = commands[index].view(2 * batch, horizon, -1)
        requests, alignment = predict(model, reference[index], view[index], history[index])
        u = requests.view_as(y)
        # One observation of burn-in, excluded from the command loss.
        action = filter_commands(u[:, 1:], u[:, 0], retention)
        fit = torch.nn.functional.smooth_l1_loss(action, y[:, 1:], beta=0.2)
        smooth = torch.diff(u, dim=1).square().mean()
        loss = fit + 0.18 * alignment + 0.04 * smooth
        if i >= decay_steps // 2:
            loss = loss + objective(selected[:, 1:], action)
        optimizer.zero_grad(set_to_none=True)
        torch.autograd.backward(loss)
        optimizer.step()
        if i < decay_steps:
            schedule.step()
        if i % 100 == 0 or i == steps - 1:
            losses.append(float(loss.detach()))
            print(i, "loss", round(losses[-1], 5), flush=True)
    return losses, FitState(
        steps=steps,
        optimizer=optimizer.state_dict(),
        schedule=schedule.state_dict(),
        sampler=generator.get_state(),
        rng=torch.get_rng_state(),
    )
