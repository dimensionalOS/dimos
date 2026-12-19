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


"""Learn scene completion from a frozen detector's dense class evidence."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

import numpy as np
from numpy.typing import NDArray
import onnx
from scipy.optimize import minimize
from scipy.special import expit
import torch
from torch import Tensor, nn
import torch.nn.functional as functional
from train_scene import inside_tote

from dimos.perception.localize.scene_centers import SceneCenters, surface_image


class SceneHead(nn.Module):
    """Combine class evidence over the entire surface, including weak peaks."""

    weights: Tensor
    bias: Tensor

    def __init__(self, weights: Tensor, bias: Tensor) -> None:
        super().__init__()
        self.register_buffer("weights", weights)
        self.register_buffer("bias", bias)

    @staticmethod
    def pool(logits: Tensor) -> Tensor:
        prob = logits.softmax(1)[:, 1:]
        # Select maxima before softmax so rounding near tied probabilities
        # cannot change which cells vote between Torch and ONNX Runtime.
        margin = logits[:, 1:] - logits[:, :1]
        peaks = prob * (margin == functional.max_pool2d(margin, 5, 1, 2))
        return torch.cat(
            [
                prob.amax((2, 3)),
                prob.square().sum((2, 3)),
                peaks.square().sum((2, 3)),
                peaks.pow(4).sum((2, 3)),
            ],
            1,
        )

    def forward(self, logits: Tensor) -> Tensor:
        return self.pool(logits) @ self.weights + self.bias


def fit(features: NDArray[np.float64], targets: NDArray[np.float64]) -> SceneHead:
    """Fit regularized logistic regression and fold standardization into the weights."""
    mu = features.mean(0)
    scale = features.std(0)
    x = np.column_stack(((features - mu) / scale, np.ones(len(targets))))

    def loss(w: NDArray[np.float64]) -> tuple[float, NDArray[np.float64]]:
        z = x @ w
        residual = expit(z) - targets
        penalty = np.r_[w[:-1], 0.0]
        return float(
            (np.logaddexp(0, z) - targets * z).sum() + 0.5 * penalty @ penalty
        ), x.T @ residual + penalty

    result = minimize(loss, np.zeros(x.shape[1]), jac=True, method="L-BFGS-B")
    weights = result.x[:-1] / scale
    return SceneHead(
        torch.tensor(weights, dtype=torch.float32),
        torch.tensor(result.x[-1] - mu @ weights, dtype=torch.float32),
    )


def attach(model: Path, head: SceneHead, dest: Path) -> None:
    """Bundle the learned scene score without re-exporting the detector."""
    base = onnx.load(str(model))
    with TemporaryDirectory() as folder:
        graph = Path(folder) / "classifier.onnx"
        torch.onnx.export(
            head,
            (torch.zeros(1, 3, 32, 32),),
            graph,
            input_names=["heatmap"],
            output_names=["score"],
            dynamic_axes={"heatmap": {2: "x", 3: "y"}},
            opset_version=17,
            dynamo=False,
        )
        classifier = onnx.load(str(graph))
    merged = onnx.compose.merge_models(
        base,
        classifier,
        [("logits", "heatmap")],
        prefix2="scene_",
        outputs=["logits", "offsets", "scene_score"],
    )
    onnx.checker.check_model(merged)
    onnx.save(merged, str(dest))


def features(
    model: SceneCenters, paths: list[Path]
) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    xs = []
    ys = []
    for path in paths:
        with np.load(path) as a:
            origin = a["origin"]
            step = model.pitch * model.stride
            nx, ny = np.ceil((a["limits"] - origin[:2]) / step).astype(int) * model.stride
            image = surface_image(a["xyz"], a["rgb"], origin, (int(nx), int(ny)), model.pitch)
            logits = model.model.run(["logits"], {"surface": image[None]})[0]
            xs.append(SceneHead.pool(torch.from_numpy(logits))[0].numpy())
            # Every load body participates, including those outside the image.
            ys.append(inside_tote(a["loads"], a["size"]).all())
    return np.asarray(xs, dtype=np.float64), np.asarray(ys, dtype=np.float64)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("detector", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--validation", type=Path, required=True)
    args = parser.parse_args()
    torch.set_num_threads(1)
    model = SceneCenters(args.detector)
    paths = [
        Path(s) for s in json.loads((args.detector.parent / "training.json").read_text())["samples"]
    ]
    x, y = features(model, paths)
    head = fit(x, y)
    attach(args.detector, head, args.output)
    val = sorted(args.validation.glob("*.npz"))
    vx, vy = features(model, val)
    report: dict[str, Any] = {}
    for split, data, truth in (("train", x, y), ("validation", vx, vy)):
        selected = (data @ head.weights.numpy() + head.bias.item()) > 0
        report[split] = dict(
            n=len(truth),
            full=int(sum(truth)),
            predicted=int(sum(selected)),
            correct=int(sum(selected == truth)),
            false_ready=int(sum(selected & (truth == 0))),
            false_incomplete=int(sum(~selected & (truth == 1))),
        )
    print(report, flush=True)
    args.output.with_suffix(".json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
