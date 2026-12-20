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

"""Fit the camera observations of an object-relative policy from rendered training attempts."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import json
from pathlib import Path
import time
from typing import Any, NamedTuple

import numpy as np
import onnxruntime as rt
import torch
from torch import Tensor
from visual_models import (
    LandmarkMaps,
    PayloadPose,
    bottle_loss,
    grasp_loss,
    grid,
    layout_loss,
    spatial_loss,
)

# 96 x 128 wrist RGB, base in mm followed by a unit axis in wrist coordinates.
POSE_SCALE = [14.0, 7.0, 19.0, 0.18, 0.08, 0.18]
TYPES = 6
PITCH_MM = 3.2


class Batch(NamedTuple):
    image: Tensor
    state: Tensor
    target: Tensor


def samples(kind: str, paths: Sequence[Path]) -> Batch:
    """Read pose labels separately. The camera policy never receives them as features."""
    images = []
    features = []
    labels = []
    for path in paths:
        with np.load(path) as a:
            images.append(a["imgs"])
            if kind == "wrist":
                with np.load(path.parent.parent / "contact" / path.name) as c:
                    held = c["contact"].all(1)
                ids = a["ticks"][:, 0]
                features.append(np.column_stack([np.eye(TYPES)[ids], a["gravity"]]))
                labels.append(np.column_stack([a["labels"][:, :6], held]))
            elif kind == "layout":
                # Membership is an offline target. The network input is still only RGB-D.
                modes = np.pad(a["membership"], ((0, 0), (0, 4)))
                labels.append(np.dstack((a["labels"], modes)))
            else:
                y = a["labels"]
                labels.append(y[:, -4:] if kind == "rim" else y)
    x = torch.from_numpy(np.concatenate(images))
    states = np.concatenate(features) if features else np.empty((len(x), 0))
    return Batch(
        x,
        torch.as_tensor(states, dtype=torch.float32),
        torch.as_tensor(np.concatenate(labels), dtype=torch.float32),
    )


def split_paths(train: list[Path], valid: list[Path]) -> None:
    """Hold back all segments and alternatives of every validation approach."""
    common = {f.stem.split("-s")[0] for f in train} & {f.stem.split("-s")[0] for f in valid}
    if common:
        raise ValueError(f"Approaches shared between fitting and validation: {sorted(common)}")


def prior_of(batch: Batch) -> Tensor:
    active = batch.state[:, :TYPES].argmax(1)
    held = batch.target[:, 6].bool()
    # Median with interpolation for even sample counts, consistent with NumPy.
    return torch.stack(
        [torch.quantile(batch.target[held & (active == k), :6], 0.5, dim=0) for k in range(TYPES)]
    )


def normal(image: Tensor) -> Tensor:
    return image.permute(0, 3, 1, 2).contiguous().float() / 127.5 - 1


def errors(kind: str, output: Tensor, batch: Batch, pixels: Tensor) -> dict[str, Any]:
    if kind == "wrist":
        keep = batch.target[:, 6] > 0
        detected = output[:, 6] > 0
        mm = torch.linalg.vector_norm(batch.target[keep, :3] - output[keep, :3], dim=1)
        return dict(
            held=int(keep.sum()),
            missed=int((keep & ~detected).sum()),
            false_grasps=int((detected & ~keep).sum()),
            empty=int((~keep).sum()),
            position_mm=np.percentile(mm.numpy(), [50, 90, 95]).round(3).tolist(),
        )
    if kind == "layout":
        maps = output[:, :-4].reshape(len(output), TYPES, 2, -1)
        evidence = maps.logsumexp(-1)
        prediction = torch.cat((evidence, torch.zeros_like(evidence[:, :, :1])), -1).argmax(2)
        uv = torch.softmax(maps.flatten(2), dim=-1).view_as(maps).sum(2) @ pixels
        distance = torch.linalg.vector_norm(uv - batch.target[:, :TYPES, :2], dim=-1) * PITCH_MM
        mode = batch.target[:, :TYPES, 2].long()
        observed = distance[mode != 2].numpy()
        return dict(
            confusion=torch.bincount((3 * mode + prediction).flatten(), minlength=9)
            .reshape(3, 3)
            .tolist(),
            position_mm=np.percentile(observed, [50, 90, 95]).round(3).tolist()
            if len(observed)
            else [],
        )
    uv = torch.softmax(output.flatten(2), dim=-1) @ pixels
    mm = torch.linalg.vector_norm(uv - batch.target, dim=-1) * PITCH_MM
    return dict(
        median_mm=np.median(mm.numpy(), axis=0).round(3).tolist(),
        p90_mm=np.percentile(mm.numpy(), 90, axis=0).round(3).tolist(),
    )


def export(
    net: LandmarkMaps | PayloadPose, path: Path, batch: Batch, size: int
) -> tuple[Tensor, float]:
    """Evaluate every validation example on CPU and after ONNX export."""
    inputs = [normal(batch.image)]
    keys = ["overhead"]
    if isinstance(net, PayloadPose):
        inputs.append(batch.state)
        keys = ["rgb", "state"]
    net = net.cpu().eval()
    first = tuple(x[:1] for x in inputs)
    torch.onnx.export(
        net,
        first,
        str(path),
        dynamo=False,
        input_names=keys,
        output_names=["offset" if len(keys) == 2 else "logits"],
        opset_version=18,
    )
    options = rt.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = rt.InferenceSession(
        str(path), sess_options=options, providers=["CPUExecutionProvider"]
    )
    with torch.no_grad():
        cpu = torch.cat(
            [net(*(x[i : i + size] for x in inputs)) for i in range(0, len(batch.image), size)]
        )
    predictions = []
    for sample in zip(*inputs, strict=True):
        feed = {name: t[None].numpy() for name, t in zip(keys, sample, strict=True)}
        predictions.append(session.run(None, feed)[0])
    deployed = torch.from_numpy(np.concatenate(predictions))
    return deployed, float((cpu - deployed).abs().max())


def train(
    kind: str,
    train_files: list[Path],
    valid_files: list[Path],
    output: Path,
    *,
    device: str,
    steps: int,
    seed: int,
    paired_axes: bool = False,
    rim_weights: Path | None = None,
) -> dict[str, Any]:
    split_paths(train_files, valid_files)
    torch.set_num_threads(2)
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    train_cpu, valid = samples(kind, train_files), samples(kind, valid_files)
    n, h, w, c = train_cpu.image.shape
    wrist = kind == "wrist"
    layout = kind == "layout"
    net: PayloadPose | LandmarkMaps
    if wrist:
        net = PayloadPose(prior_of(train_cpu), torch.tensor(POSE_SCALE), paired_axes=paired_axes)
    elif layout:
        net = LandmarkMaps(2 * TYPES + 4, h, w)
        if rim_weights:
            # Start from the four-corner model and keep the new base maps independent.
            weights = net.state_dict()
            for name, value in torch.load(
                rim_weights, map_location="cpu", weights_only=True
            ).items():
                dst = weights[name]
                if dst.shape == value.shape:
                    dst.copy_(value)
                else:
                    dst[-4:].copy_(value)
    else:
        net = LandmarkMaps(train_cpu.target.shape[1], h, w)
    net.to(device)
    data = Batch(*(col.to(device) for col in train_cpu))
    pixels = grid(h, w).to(device)
    batch = 48 if wrist else (14 if layout else 16)
    balanced = []
    if wrist and paired_axes:
        # Half of each batch samples the six identities equally. One
        # difficult pose may have many more rehearsal branches than others.
        identity = train_cpu.state[:, :TYPES].argmax(1).numpy()
        balanced = [np.flatnonzero(identity == k) for k in range(TYPES)]
    opt = torch.optim.AdamW(net.parameters(), lr=0.002, weight_decay=0.002 if wrist else 0.0001)
    cycle = torch.optim.lr_scheduler.OneCycleLR(
        opt,
        max_lr=0.002 if wrist or layout else 0.003,
        total_steps=steps,
        pct_start=0.1 if layout else 0.08,
    )
    begin = time.perf_counter_ns()
    curve = []
    for step in range(1, steps + 1):
        if balanced:
            draw = np.concatenate(
                [rng.integers(n, size=batch // 2), *(rng.choice(g, size=4) for g in balanced)]
            )
        else:
            draw = rng.integers(n, size=batch)
        ids = torch.as_tensor(draw, device=device)
        rgb = normal(data.image[ids])
        jitter = torch.randn((batch, c, 1, 1), device=device)
        noise = 0.019 if balanced else (0.025 if wrist else 0.02)
        rgb = rgb + jitter * (0.04 if wrist else 0.035) + torch.randn_like(rgb) * noise
        target = data.target[ids]
        if isinstance(net, PayloadPose):
            pose = net(rgb, data.state[ids])
            loss = bottle_loss(pose, target) if paired_axes else grasp_loss(pose, target, net.scale)
        elif layout:
            loss = layout_loss(net(rgb), target, pixels)
        else:
            loss = spatial_loss(net(rgb), target, pixels)
        opt.zero_grad(set_to_none=True)
        torch.autograd.backward(loss)
        opt.step()
        cycle.step()
        if step % 200 == 0 or step in (1, steps):
            row = dict(step=step, loss=loss.item(), seconds=(time.perf_counter_ns() - begin) * 1e-9)
            print(row, flush=True)
            curve.append(row)
    output.mkdir(exist_ok=True, parents=True)
    torch.save(net.cpu().state_dict(), output / f"{kind}.pt")
    predictions, export_error = export(net, output / f"{kind}.onnx", valid, batch)
    result = errors(kind, predictions, valid, pixels.cpu())
    if isinstance(net, PayloadPose):
        baseline = torch.column_stack(
            (valid.state[:, :TYPES] @ net.mean, torch.ones(len(valid.image)))
        )
        result["prior_mm"] = errors(kind, baseline, valid, pixels.cpu())["position_mm"]
    result.update(
        training_frames=n, validation_frames=len(valid.image), max_export_error=export_error
    )
    report = dict(
        kind=kind,
        paired_axes=bool(balanced),
        rim_weights=str(rim_weights) if rim_weights else None,
        device=device,
        seed=seed,
        steps=steps,
        train=list(map(str, train_files)),
        valid=list(map(str, valid_files)),
        curve=curve,
        result=result,
    )
    (output / f"{kind}.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("start", "rim", "wrist", "layout"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--train", nargs="+", type=Path, required=True)
    parser.add_argument("--valid", nargs="+", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--steps", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=221)
    parser.add_argument(
        "--rim-weights", type=Path, help="Initialize layout training from a fitted rim.pt"
    )
    parser.add_argument(
        "--paired-axes",
        action="store_true",
        help="For wrist RGB, share each bottle shape across both hands and fit its axis and position.",
    )
    args = parser.parse_args()
    print(
        train(
            args.kind,
            args.train,
            args.valid,
            args.output,
            device=args.device,
            steps=args.steps,
            seed=args.seed,
            paired_axes=args.paired_axes,
            rim_weights=args.rim_weights,
        )
    )


if __name__ == "__main__":
    main()
