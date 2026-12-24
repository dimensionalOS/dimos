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

from collections.abc import Callable
from pathlib import Path
import sys
from typing import Any
from zipfile import ZipFile

import numpy as np
import pytest

from dimos.models.segmentation.yoloe import YoloeBoxSegmenter
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.detection.detectors import ultralytics_utils
from dimos.perception.detection.detectors.person.yolo import YoloPersonDetector
from dimos.perception.detection.detectors.yolo import Yolo2DDetector
from dimos.perception.detection.detectors.yoloe import Yoloe2DDetector
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
from dimos.perception.detection.type.detection3d.imageDetections3DPC import ImageDetections3DPC


@pytest.mark.parametrize(
    "factory", [Yolo2DDetector, YoloPersonDetector, Yoloe2DDetector, YoloeBoxSegmenter]
)
def test_without_ultralytics_the_error_names_the_extra(
    factory: Callable[[], Any], monkeypatch: pytest.MonkeyPatch
) -> None:
    # None makes `import ultralytics` fail, as if the package were not installed.
    monkeypatch.setitem(sys.modules, "ultralytics", None)

    with pytest.raises(ImportError, match="Install the yolo extra"):
        factory()


@pytest.mark.parametrize(
    ("factory", "constructor", "kwargs"),
    [
        (Yolo2DDetector, "YOLO", {"task": "detect"}),
        (YoloPersonDetector, "YOLO", {"task": "track"}),
        (Yoloe2DDetector, "YOLOE", {}),
    ],
)
def test_custom_model_directory_keeps_its_positional_argument(
    factory: Callable[..., Any],
    constructor: str,
    kwargs: dict[str, str],
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    mocker: Any,
) -> None:
    weights = tmp_path / "custom.pt"
    weights.touch()
    (tmp_path / "botsort.yaml").touch()
    backend = mocker.MagicMock()
    monkeypatch.setitem(sys.modules, "ultralytics", backend)

    detector = factory(tmp_path, weights.name, "cpu")

    getattr(backend, constructor).assert_called_once_with(weights, **kwargs)
    assert detector.device == "cpu"


@pytest.mark.parametrize("in_directory", [True, False])
def test_missing_custom_checkpoint_is_not_downloaded(in_directory: bool, tmp_path: Path) -> None:
    args = ("custom.pt", tmp_path) if in_directory else (str(tmp_path / "custom.pt"),)

    with pytest.raises(FileNotFoundError, match="custom.pt"):
        ultralytics_utils.checkpoint_path(*args)

    assert list(tmp_path.iterdir()) == []


@pytest.mark.self_hosted
def test_interrupted_checkpoint_download_is_retried(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: Any
) -> None:
    monkeypatch.setattr(ultralytics_utils, "CACHE_DIR", tmp_path)
    name = "yolo11n.pt"
    cached = tmp_path / "ultralytics" / name

    def interrupted(staged: Path) -> str:
        staged.write_bytes(b"partial")
        raise OSError("disconnected")

    def successful(staged: Path) -> str:
        with ZipFile(staged, "w") as archive:
            archive.writestr("weights", b"complete")
        return str(staged)

    download = mocker.patch(
        "ultralytics.utils.downloads.attempt_download_asset", side_effect=interrupted
    )
    with pytest.raises(OSError, match="disconnected"):
        ultralytics_utils.checkpoint_path(name)
    assert not cached.exists()

    # Prior releases wrote directly to the cache and could leave this partial file.
    cached.write_bytes(b"PK\x03\x04")
    download.side_effect = successful
    with ZipFile(ultralytics_utils.checkpoint_path(name)) as archive:
        assert archive.read("weights") == b"complete"
    assert ultralytics_utils.checkpoint_path(name) == cached
    assert download.call_count == 2


@pytest.mark.self_hosted
@pytest.mark.parametrize(
    ("image_shape", "mask_shape", "mask_box", "foreground"),
    [
        ((360, 640), (384, 640), (40, 12, 60, 32), (40, 0, 60, 20)),
        # 1084 rows scale to 361.33, rounded to 361, with 11 padding rows above and 12 below.
        ((1084, 1920), (384, 640), (100, 356, 180, 366), (300, 1036, 540, 1066)),
        ((1920, 1084), (640, 384), (356, 100, 366, 180), (1036, 300, 1066, 540)),
        # 705 rows scale to 352.5, rounded to 352: already a multiple of 32, so no padding.
        ((705, 1280), (352, 640), (600, 100, 630, 140), (1200, 200, 1260, 280)),
        # An exported model with a fixed 384x640 input: 64 padding columns on each side.
        ((480, 640), (384, 640), (104, 200, 144, 240), (50, 250, 100, 300)),
        # The last mask cell reaches column 191, beyond the source crop ending at 190.
        ((126, 192), (64, 96), (88, 0, 96, 8), (176, 0, 190, 16)),
    ],
    ids=[
        "padded",
        "resized-odd-padding",
        "portrait",
        "resized-without-padding",
        "rectangular-input",
        "mask-past-fractional-box",
    ],
)
def test_segmentation_mask_excludes_letterbox_padding(
    image_shape: tuple[int, int],
    mask_shape: tuple[int, int],
    mask_box: tuple[int, int, int, int],
    foreground: tuple[int, int, int, int],
) -> None:
    # The self-hosted job installs the optional yolo extra.
    import torch
    from ultralytics.engine.results import Results

    image = Image(np.zeros((*image_shape, 3), dtype=np.uint8), format=ImageFormat.BGR)
    # The mask has the size of the letterboxed model input, but boxes use source coordinates.
    x1, y1, x2, y2 = mask_box
    masks = torch.zeros((2, *mask_shape), dtype=torch.uint8)
    masks[0, y1:y2, x1:x2] = 1
    # The box includes background on the left. The second mask is empty.
    left, top, right, bottom = foreground
    boxes = torch.tensor([[left - 4.5, top, right + 0.75, bottom, 0.9, 0]] * 2)
    result = Results(image.data, "frame", {0: "cup"}, boxes=boxes, masks=masks)

    detections = ultralytics_utils.detections_from_results(image, [result])
    # Stay inside the 10 cm depth gap so clustering cannot hide a background sample.
    data = np.full(image_shape, 2050, dtype=np.uint16)
    data[top:bottom, left:right] = 2000
    depth = Image(data, format=ImageFormat.DEPTH16, ts=image.ts)
    camera = CameraInfo.from_intrinsics(500, 500, 0, 0, image.width, image.height)
    lifted = ImageDetections3DPC.from_depth(detections, depth, camera, Transform.identity(), [])
    assert len(lifted) == 1
    points, _ = lifted.detections[0].pointcloud.as_numpy()
    np.testing.assert_allclose(points[:, 2], 2.0)

    det = detections.detections[0]
    assert isinstance(det, Detection2DSeg)
    rows, cols = np.nonzero(det.mask)
    assert (cols.min(), rows.min(), cols.max() + 1, rows.max() + 1) == foreground
