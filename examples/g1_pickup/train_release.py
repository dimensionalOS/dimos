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


"""Distill post-trial corrections into the existing sensor-only ONNX controller."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter
from typing import Any

import numpy as np
import onnx
from onnx import compose, helper
import onnxruntime as ort
import torch
from torch import Tensor, nn
from visual_mimic import SensorPolicy, paired_policy, train_sequences

from dimos.autoresearch.sequence import windows


def dataset(folder: Path, records: list[dict[str, Any]]) -> dict[str, Tensor]:
    samples = []
    for i, record in enumerate(records):
        with np.load(folder / (record["signature"] + ".npz")) as tape:
            samples.append(
                dict(
                    **tape,
                    trial=np.full(len(tape["tick"]), i),
                    miss=np.full(len(tape["tick"]), not record["retained"]),
                )
            )
    return {k: torch.from_numpy(np.concatenate([s[k] for s in samples])) for k in samples[0]}


def balanced(data: dict[str, Tensor]) -> Tensor:
    index = torch.from_numpy(windows(data["trial"].numpy(), data["tick"].numpy(), 5, 10))
    failed = data["miss"][index[:, 0]]
    keep, miss = index[~failed], index[failed]
    return torch.cat((keep, miss[torch.arange(len(keep)) % len(miss)]))


class Recovery(nn.Module):
    """Only learn insertion, opening and withdrawal. Keep the prior pickup and torso."""

    def __init__(self, actor: nn.Module, gain: float) -> None:
        super().__init__()
        self.actor = actor
        self.gain = gain

    def forward(self, depth: Tensor, history: Tensor) -> Tensor:
        phase = history[:, -1, :9]
        arm = phase[:, 4:].sum(1, keepdim=True)
        tilt = phase[:, 4:7].sum(1, keepdim=True)
        jaw = phase[:, 6:8].sum(1, keepdim=True)
        mask = torch.cat((arm, arm, arm, tilt, tilt, torch.zeros_like(arm), jaw), dim=1)
        result: Tensor = self.gain * mask * self.actor(depth, history)
        return result


def export(base: Path, path: Path, actor: Recovery, view: Tensor, history: Tensor) -> float:
    """Share the two existing inputs and preserve the original graph and its parameters."""
    residual = path.with_suffix(".delta.onnx")
    torch.onnx.export(
        actor,
        (view[:1], history[:1]),
        str(residual),
        input_names=["depth", "history"],
        output_names=["correction"],
        opset_version=18,
        dynamo=False,
    )
    model = onnx.load(str(base))
    delta = compose.add_prefix(onnx.load(str(residual)), "update/", rename_inputs=False)
    for node in model.graph.node:
        for i, name in enumerate(node.output):
            if name == "action":
                node.output[i] = "prior"
    model.graph.initializer.extend(delta.graph.initializer)
    model.graph.node.extend(delta.graph.node)
    model.graph.node.append(
        helper.make_node("Add", ["prior", delta.graph.output[0].name], ["action"])
    )
    onnx.checker.check_model(model)
    onnx.save(model, str(path))
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1

    def run(file: Path) -> Tensor:
        session = ort.InferenceSession(
            str(file), sess_options=opts, providers=["CPUExecutionProvider"]
        )
        return torch.from_numpy(
            np.concatenate(
                [
                    session.run(["action"], {"depth": v[None].numpy(), "history": h[None].numpy()})[
                        0
                    ]
                    for v, h in zip(view, history, strict=True)
                ]
            )
        )

    with torch.no_grad():
        expected = run(base) + actor(view, history)
        output = run(path)
    torch.testing.assert_close(output, expected, atol=2e-5, rtol=2e-5)
    return float((output - expected).abs().max())


@torch.no_grad()
def diagnostics(actor: Recovery, data: dict[str, Tensor]) -> dict[str, float]:
    y = data["target"]
    u = torch.cat(
        [
            actor(data["image"][i : i + 128], data["history"][i : i + 128])
            for i in range(0, len(y), 128)
        ]
    )
    miss = data["miss"]
    return dict(
        miss_zero_mse=float(y[miss].square().mean()),
        miss_mse=float((u[miss] - y[miss]).square().mean()),
        retained_mse=float(u[~miss].square().mean()),
    )


def train(folder: Path, base: Path, out: Path, steps: int, seed: int) -> None:
    torch.set_num_threads(3)
    torch.manual_seed(seed)
    records = json.loads((folder / "index.json").read_text())
    data = dataset(folder, [r for r in records if not r["validation"]])
    valid = dataset(folder, [r for r in records if r["validation"]])
    pool = balanced(data)
    print("Exposure windows after balancing", len(pool), flush=True)
    model = paired_policy((30, 40), 25, data["privileged"].shape[1], 7, 3)
    start = perf_counter()
    losses, _ = train_sequences(
        model,
        data["privileged"],
        data["image"],
        data["history"],
        data["target"],
        pool,
        steps=steps,
        batch=16,
        retention=0.8**10,
        seed=seed,
        objective=lambda ix, u: u.new_zeros(()),
        decay_steps=steps,
    )
    seconds = perf_counter() - start
    out.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), out / "recovery.pt")
    actor = Recovery(SensorPolicy(model), 1.0).eval()
    report: dict[str, Any] = dict(
        steps=steps,
        seed=seed,
        seconds=seconds,
        loss=losses,
        base=hashlib.sha256(base.read_bytes()).hexdigest(),
        index=hashlib.sha256((folder / "index.json").read_bytes()).hexdigest(),
    )
    ids = torch.linspace(0, len(valid["history"]) - 1, 128).long()
    for gain in (0.5, 1.0):
        actor.gain = gain
        dest = out / f"motion-{gain}.onnx"
        report[dest.name] = dict(
            validation=diagnostics(actor, valid),
            max_error=export(base, dest, actor, valid["image"][ids], valid["history"][ids]),
            sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),
        )
        print(dest, report[dest.name], flush=True)
    (out / "fit.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("base", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--steps", type=int, required=True)
    parser.add_argument("--seed", type=int, required=True)
    args = parser.parse_args()
    train(args.folder, args.base, args.out, args.steps, args.seed)
