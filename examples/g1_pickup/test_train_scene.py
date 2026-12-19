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


"""Training labels, RGB-D isolation and metric augmentations."""

from pathlib import Path
from typing import Any

from center_train import CenterNet, export, objective
import numpy as np
from render_scene import supported_load
from scipy.spatial.transform import Rotation
import torch
from train_inventory import SceneHead, attach
from train_scene import reflect, sample

from dimos.perception.localize.scene_centers import SceneCenters, surface_image


def test_free_body_poses_change_targets_only(tmp_path: Path) -> None:
    path = tmp_path / "view.npz"
    geometry: list[dict[str, Any]] = [{"round": False, "width": 0.064, "tip": [0.02, 0, 0.2]}] * 2
    poses = np.array(
        [[0.25, 0.25, 0, 1, 0, 0, 0], [0.27, 0.34, 0.01, 1, 0, 0, 0], [0.44, 0.45, 0, 1, 0, 0, 0]]
    )
    poses[0, 3:] = Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True)
    pixels: dict[str, Any] = dict(
        xyz=np.array([[0.29, 0.34, 0.21]], np.float32),
        rgb=np.array([[80, 140, 200]], np.uint8),
        origin=np.zeros(3, np.float32),
        limits=np.array([0.5, 0.5]),
        size=np.array([0.26, 0.12, 0.17]),
    )
    np.savez(path, **pixels, loads=poses)
    first, labels, xy, inside = sample(path, geometry, None)
    assert inside.tolist() == [True, False]
    np.testing.assert_allclose(xy, [[27, 34], [44, 45]])
    np.testing.assert_allclose(labels[[0, 3, 6, 7], 27, 34], [2, 0.4, 1, 0])
    assert labels[0, 44, 45] == 1
    poses[0, 3:] = [1, 0, 0, 0]
    np.savez(path, **pixels, loads=poses)
    second, changed, _, outside = sample(path, geometry, None)
    assert not outside.any()
    assert changed[0, 27, 34] == 1
    np.testing.assert_array_equal(first, second)


def test_reflection_preserves_bottle_geometry() -> None:
    image = np.arange(24, dtype=np.float32).reshape(1, 1, 4, 6)
    labels = np.zeros((1, 8, 2, 3), np.float32)
    labels[0, :, 0, 0] = [1, 0.2, -0.4, 0.6, 0.8, -0.6, 1, -2]
    ix, x = reflect(image, labels, 2)
    iy, y = reflect(image, labels, 3)
    np.testing.assert_array_equal(ix[0, 0, -1], image[0, 0, 0])
    np.testing.assert_array_equal(iy[0, 0, :, -1], image[0, 0, :, 0])
    np.testing.assert_allclose(x[0, :, -1, 0], [1, -0.2, -0.4, 0.6, 0.8, 0.6, -1, -2])
    np.testing.assert_allclose(y[0, :, 0, -1], [1, 0.2, 0.4, 0.6, 0.8, 0.6, 1, 2])


def test_dynamic_export_with_arbitrary_classes_and_no_attributes(tmp_path: Path) -> None:
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(613)
        model = CenterNet(classes=3, attributes=0)
        image = torch.rand(1, 6, 40, 52)
        target = torch.zeros(1, 3, 20, 26)
        target[0, 0, 9, 10] = 3
        loss = objective(model, image, target)
        assert torch.isfinite(loss)
        path = tmp_path / "scene.onnx"
        export(model, path)
        deployed = SceneCenters(path)
        assert deployed.pitch * deployed.stride == 0.01
        outputs = deployed.model.run(["logits", "offsets"], {"surface": image.numpy()})
        with torch.no_grad():
            for out, expected in zip(outputs, model(image), strict=True):
                np.testing.assert_allclose(out, expected.numpy(), atol=1e-6)


def test_scene_score_shares_the_detector_forward_pass(tmp_path: Path) -> None:
    with torch.random.fork_rng(devices=[]):
        torch.manual_seed(77)
        base = tmp_path / "objects.onnx"
        combined = tmp_path / "scene.onnx"
        export(CenterNet(2, 5), base)
        head = SceneHead(torch.arange(6, dtype=torch.float32), torch.tensor(-1.0))
        attach(base, head, combined)
        model = SceneCenters(combined)
        zeros = np.zeros(3, np.float32)
        points = np.array([[0.2, 0.1, 0.4]], np.float32)
        colors = np.array([[255, 40, 130]], np.uint8)
        image = surface_image(points, colors, zeros, (80, 60), model.pitch)
        logits = SceneCenters(base).model.run(["logits"], {"surface": image[None]})[0]
        expected = float(head(torch.from_numpy(logits)).item())
        _, predicted = model.observe(points, colors, zeros, (0.4, 0.3))
        np.testing.assert_allclose(predicted, expected, rtol=1e-5)
        assert SceneCenters(base).observe(points, colors, zeros, (0.4, 0.3))[1] is None


def test_regrasp_targets_barrel_and_mirrors_undirected_axis(tmp_path: Path) -> None:
    path = tmp_path / "fallen.npz"
    geometry = [{"round": True, "width": 0.06, "tip": [0.0, 0.0, 0.16], "grasp_m": 0.05}]
    turn = Rotation.from_euler("ZY", [np.pi / 6, np.pi / 2]).as_quat(scalar_first=True)
    loads = np.array([[0.15, 0.15, 0, 1, 0, 0, 0], [0.4, 0.4, 0.03, *turn]])
    np.savez(
        path,
        loads=loads,
        origin=np.zeros(3, np.float32),
        limits=np.ones(2),
        size=np.array([0.25, 0.18, 0.12]),
        xyz=np.array([[0.4, 0.4, 0.06]], np.float32),
        rgb=np.array([[50, 20, 10]], np.uint8),
    )
    image, labels, points, _ = sample(path, geometry, None, regrasp=True)
    np.testing.assert_allclose(points, [[40 + 5 * np.cos(np.pi / 6), 42.5]])
    x, y = np.floor(points[0]).astype(int)
    np.testing.assert_allclose(labels[[0, 4, 5, 8], x, y], [3, 0.5, np.sqrt(0.75), 3])
    _, flipped = reflect(image[None], labels[None], 2)
    np.testing.assert_allclose(flipped[0, [0, 4, 5, 8], -x - 1, y], [3, 0.5, -np.sqrt(0.75), 3])


def test_settled_load_must_be_connected_to_tote_without_external_support() -> None:
    table, tote, seated, horizontal = range(4)
    bodies = [tote, seated, horizontal]
    base = [(table, tote), (seated, tote)]
    assert not supported_load(bodies, base)
    pile = [*base, (horizontal, seated)]
    assert supported_load(bodies, pile)
    assert not supported_load(bodies, [*pile, (table, horizontal)])
