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

"""SAM 3 as localize's detector and segmenter, on the fake SAM 3 module."""

from collections.abc import Iterator

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.models.segmentation import sam3_detector
from dimos.models.segmentation.fake_sam3 import FakeSam3Segmentation
from dimos.models.segmentation.sam3 import Sam3Error
from dimos.models.segmentation.sam3_detector import Sam3BoxSegmenter, Sam3Detector
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
from dimos.perception.localize import dandetect
from dimos.perception.localize.dandetect import DanDetector, MaskDetector
from dimos.perception.localize.localize import detect_frame
from dimos.perception.localize.types import LocalizeParams
from dimos.protocol.rpc.rpc_utils import RemoteError

MAGENTA = (255, 0, 255)
CYAN = (0, 255, 255)


@pytest.fixture
def fake() -> Iterator[FakeSam3Segmentation]:
    module = FakeSam3Segmentation(colors={"magenta": MAGENTA, "cyan": CYAN})
    try:
        yield module
    finally:
        module.stop()


def picture() -> Image:
    rgb = np.zeros((48, 64, 3), np.uint8)
    rgb[10:20, 30:50] = MAGENTA
    rgb[30:40, 5:15] = CYAN
    return Image.from_numpy(rgb, format=ImageFormat.RGB, frame_id="cam", ts=3.0)


def test_the_detector_finds_each_query_as_masks(fake: FakeSam3Segmentation) -> None:
    detector = Sam3Detector(fake)
    assert isinstance(detector, MaskDetector)

    found = list(detector.query_masks(picture(), ["cyan cube", "magenta block", "red"], 0.5))

    assert [(d.name, d.class_id, d.track_id) for d in found] == [
        ("cyan cube", 0, 0),
        ("magenta block", 1, 1),
    ]
    magenta = found[1]
    assert isinstance(magenta, Detection2DSeg)
    assert magenta.bbox == (30.0, 10.0, 49.0, 19.0)
    assert magenta.ts == 3.0 and magenta.confidence == pytest.approx(0.9)
    assert int((magenta.mask > 0).sum()) == 200
    # Below its threshold nothing is found.
    assert len(detector.query_masks(picture(), ["magenta"], 0.95)) == 0


def test_the_detector_scores_a_box_for_the_query_that_found_it(fake: FakeSam3Segmentation) -> None:
    boxes, scores = Sam3Detector(fake).query_score_rows(picture(), ["magenta", "cyan"], 0.5)
    np.testing.assert_allclose(boxes, [[30, 10, 49, 19], [5, 30, 14, 39]])
    np.testing.assert_allclose(scores, [[0.9, 0.0], [0.0, 0.9]])


def test_localize_keeps_the_detector_masks_for_the_active_queries(
    fake: FakeSam3Segmentation,
) -> None:
    found = detect_frame(picture(), ["magenta", "cyan"], [1], Sam3Detector(fake), 0.4)
    assert [(type(d), d.name, d.track_id) for d in found] == [(Detection2DSeg, "cyan", 0)]


def test_the_segmenter_gives_each_box_its_label_s_mask(fake: FakeSam3Segmentation) -> None:
    image = picture()
    boxed = Detection2DBBox(
        bbox=(28.0, 8.0, 52.0, 22.0),
        track_id=7,
        class_id=2,
        confidence=0.6,
        name="magenta",
        ts=image.ts,
        image=image,
    )
    nothing = Detection2DBBox(
        bbox=(0.0, 0.0, 4.0, 4.0),
        track_id=8,
        class_id=2,
        confidence=0.6,
        name="magenta",
        ts=image.ts,
        image=image,
    )
    (masked,) = Sam3Detector(fake).query_masks(image, ["cyan"], 0.5)

    out = list(Sam3BoxSegmenter(fake).segment(ImageDetections2D(image, [boxed, nothing, masked])))

    assert [d.track_id for d in out] == [7, masked.track_id]
    assert isinstance(out[0], Detection2DSeg)
    assert (out[0].class_id, out[0].confidence) == (2, 0.6)
    assert int((out[0].mask > 0).sum()) == 200
    assert out[1] is masked


def test_sam3_is_registered_as_a_detector_and_a_segmenter_on_the_module_ref(
    fake: FakeSam3Segmentation,
) -> None:
    assert dandetect.DETECTORS["sam3"].build == f"{sam3_detector.__name__}:Sam3Detector"
    assert dandetect.SEGMENTERS["sam3"].build == f"{sam3_detector.__name__}:Sam3BoxSegmenter"
    assert dandetect.DETECTORS["sam3"].shift == {"candidate_floor": 0.15}
    models = DanDetector("none", "sam3", "sam3", segmentation=fake)
    with models:
        assert len(models.detector.query_masks(picture(), ["magenta"], 0.5)) == 1
        assert isinstance(models.segmenter, Sam3BoxSegmenter)
    # Still on SAM 3's score scale.
    assert models.shifted(LocalizeParams()).candidate_floor == pytest.approx(0.40)
    with pytest.raises(ValueError, match="segmentation module"):
        DanDetector("none", "owlv2", "sam3")


def test_the_stages_normalize_what_they_send(mocker: MockerFixture) -> None:
    ref = mocker.Mock()
    ref.segment.return_value = []
    image = picture()
    box = Detection2DBBox((1, 2, 3, 4), 0, 0, 0.5, "cup", image.ts, image)  # type: ignore[arg-type]

    Sam3BoxSegmenter(ref, threshold=0.3).segment(ImageDetections2D(image, [box]))

    (sent, text), kwargs = ref.segment.call_args
    assert sent.dtype == np.uint8 and sent.flags.c_contiguous and sent.shape == (48, 64, 3)
    assert text == "cup"
    assert kwargs == {"boxes": [[1.0, 2.0, 3.0, 4.0]], "threshold": 0.3, "mask_threshold": None}
    assert all(type(value) is float for value in kwargs["boxes"][0])


def test_remote_failures_keep_their_message(mocker: MockerFixture) -> None:
    ref = mocker.Mock()
    ref.segment.side_effect = RemoteError(
        "Sam3Error", "dimos.models.segmentation.sam3", ("SAM 3 has not been started",), "tb"
    )

    with pytest.raises(Sam3Error) as raised:
        Sam3Detector(ref).query_masks(picture(), ["cup"], 0.4)

    assert str(raised.value) == "SAM 3 has not been started"
    assert isinstance(raised.value.__cause__, RemoteError)
