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


"""Learn object centers, containment and grasp geometry from simulated RGB-D recordings."""

import argparse
import copy
import json
from pathlib import Path
import time
from typing import Any

from center_train import PITCH, STEP, CenterNet, encode, export, objective
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation
import torch

from dimos.perception.localize.scene_centers import surface_image


def inside_tote(loads: NDArray[np.float64], size: NDArray[np.float64]) -> NDArray[np.bool_]:
    """Label each base in the tote frame, independent of visibility."""
    base = loads[1:, :3]
    rotations = Rotation.from_quat(loads[:, 3:], scalar_first=True).as_matrix()
    local = (base - loads[0, :3]) @ rotations[0]
    inside: NDArray[np.bool_] = (
        (abs(local[:, :2]) < (size[:2] / 2 - 0.005)).all(1)
        & (local[:, 2] > -0.003)
        & (local[:, 2] < size[2])
    )
    return inside


def sample(
    path: Path, geometry: list[dict[str, Any]], random: np.random.Generator | None
) -> tuple[NDArray[np.float32], NDArray[np.float32], NDArray[np.float64], NDArray[np.bool_]]:
    """Use poses for labels only. The network input is entirely camera-derived."""
    with np.load(path) as a:
        xyz, rgb, origin, loads, size, limits = (
            a[key] for key in ("xyz", "rgb", "origin", "loads", "size", "limits")
        )
    base = loads[1:, :3]
    rotations = Rotation.from_quat(loads[:, 3:], scalar_first=True).as_matrix()
    inside = inside_tote(loads, size)
    # Each teacher label is a body base on this worktop or inside this tote.
    ids = (
        (base[:, 2] > origin[2] - 0.01)
        & (base[:, :2] >= origin[:2]).all(1)
        & (base[:, :2] < limits).all(1)
    )
    nx, ny = np.ceil((limits - origin[:2]) / STEP).astype(int) * 2
    shape = (int(nx), int(ny))
    tips = np.einsum("bij,bj->bi", rotations[1:], np.asarray([row["tip"] for row in geometry]))
    yaw = np.arctan2(rotations[1:, 1, 0], rotations[1:, 0, 0])
    yaw[[row["round"] for row in geometry]] = 0
    width = np.array([row["width"] for row in geometry])
    # The grasp passes the paddle midpoint, halfway between stem and tip.
    paddle_xy = tips[:, :2] * 0.5
    attrs = np.column_stack((width / STEP - 6, np.cos(4 * yaw), np.sin(4 * yaw), paddle_xy / STEP))
    if random is not None:
        origin += random.uniform([-0.01, -0.01, -0.004], [0.01, 0.01, 0.004])
    image = surface_image(xyz, rgb, origin, shape, PITCH)
    xy = (base[:, :2] - origin[:2]) / STEP
    target = encode(
        (shape[0] // 2, shape[1] // 2), xy[ids], 1 + inside[ids].astype(np.int64), attrs[ids]
    )
    return image, target, xy[ids], inside[ids]


def reflect(
    inputs: NDArray[np.float32], labels: NDArray[np.float32], axis: int
) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
    """Mirror an NCHW crop, its center offsets, sin(4 yaw) and paddle vector."""
    flipped = np.flip(labels, axis).copy()
    flipped[:, [2, 5, 7] if axis == 3 else [1, 5, 6]] *= -1
    return np.flip(inputs, axis).copy(), flipped


def train(args: argparse.Namespace) -> None:
    torch.manual_seed(args.seed)
    torch.set_num_threads(4)
    gen = np.random.default_rng(args.seed)
    rows = sorted(args.data.glob(args.pattern))
    for folder in args.additional:
        rows.extend(sorted(folder.glob("*.npz")))
    geometry = json.loads((args.data / "geometry.json").read_text())
    start = time.monotonic()
    device = args.device
    model = CenterNet(2, 5).to(device)
    print("Device", device, "Examples", len(rows), flush=True)
    data = []
    for i, path in enumerate(rows):
        image, target, xy, _ = sample(path, geometry, gen)
        data.append((image, target, xy))
        if i % 500 == 0:
            print("Loaded", i, round(time.monotonic() - start, 1), flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr)
    schedule = torch.optim.lr_scheduler.OneCycleLR(opt, args.lr, args.steps, pct_start=0.08)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "training.json").write_text(
        json.dumps(dict(vars(args), samples=[str(p) for p in rows]), default=str, indent=2)
    )
    t = time.monotonic()
    total = torch.zeros((), device=device)
    for i in range(1, args.steps + 1):
        crops = []
        targets = []
        for j in gen.integers(len(data), size=args.batch):
            img, target, xy = data[j]
            # Include empty worktop, foreground hands and edges in the loss.
            # Object-centered crops alone never expose much of the workspace.
            if len(xy) and gen.random() >= args.background:
                a, b = xy[gen.integers(len(xy))]
                x = min(max(int(a) - gen.integers(7, 25), 0), target.shape[1] - 32)
                y = min(max(int(b) - gen.integers(7, 25), 0), target.shape[2] - 32)
            else:
                x, y = gen.integers(np.asarray(target.shape[1:]) - 31)
            crops.append(img[:, 2 * x : 2 * x + 64, 2 * y : 2 * y + 64])
            targets.append(target[:, x : x + 32, y : y + 32])
        inputs = np.stack(crops)
        labels = np.stack(targets)
        inputs[:, 3:] *= gen.uniform(0.85, 1.15, size=(len(inputs), 3, 1, 1))
        for axis in (3, 2):
            if gen.random() < 0.5:
                inputs, labels = reflect(inputs, labels, axis)
        opt.zero_grad(set_to_none=True)
        loss = objective(
            model, torch.from_numpy(inputs).to(device), torch.from_numpy(labels).to(device)
        )
        torch.autograd.backward(loss)
        opt.step()
        schedule.step()
        total += loss.detach()
        if i % 100 == 0 or i == 1:
            print(
                "update",
                i,
                "loss",
                round(total.item() / (1 if i == 1 else 99 if i == 100 else 100), 5),
                "elapsed",
                round(time.monotonic() - t, 1),
                flush=True,
            )
            total.zero_()
        if i in (500, 1500, 3000, args.steps):
            export(copy.deepcopy(model), args.output / f"scene-{i}.onnx")
    print("total", round(time.monotonic() - start, 2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--additional", type=Path, action="append", default=[])
    parser.add_argument("--pattern", required=True, help="Glob for training exposures only")
    parser.add_argument("--seed", type=int, default=3249)
    parser.add_argument("--steps", type=int, default=4000)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--lr", type=float, default=0.003)
    parser.add_argument(
        "--background",
        type=float,
        default=0.35,
        help="Fraction of crops sampled uniformly over the entire support",
    )
    train(parser.parse_args())
