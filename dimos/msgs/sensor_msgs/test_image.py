# Copyright 2025-2026 Dimensional Inc.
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

from unittest.mock import MagicMock

import numpy as np
import pytest
from reactivex.testing import ReactiveTest, TestScheduler

from dimos.msgs.raw.sensor_msgs.Image import Image as LCMImage
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat, sharpness_barrier
from dimos.utils.data import get_data


@pytest.fixture
def img():
    image_file_path = get_data("b8cf30439b41033ccb04b09b9fc8388d/cafe.jpg")
    return Image.from_file(str(image_file_path))


def test_file_load(img: Image) -> None:
    assert isinstance(img.data, np.ndarray)
    assert img.width == 1024
    assert img.height == 771
    assert img.channels == 3
    assert img.shape == (771, 1024, 3)
    assert img.data.dtype == np.uint8
    assert img.format == ImageFormat.BGR
    assert img.frame_id == ""
    assert isinstance(img.ts, float)
    assert img.ts > 0
    assert img.data.flags["C_CONTIGUOUS"]


def test_lcm_encode_decode(img: Image) -> None:
    binary_msg = img.lcm_encode()
    decoded_img = Image.lcm_decode(binary_msg)

    assert isinstance(decoded_img, Image)
    assert decoded_img is not img
    assert decoded_img == img


def test_rgb_bgr_conversion(img: Image) -> None:
    rgb = img.to_rgb()
    assert not rgb == img
    assert rgb.to_bgr() == img


def test_opencv_conversion(img: Image) -> None:
    ocv = img.to_opencv()
    decoded_img = Image.from_opencv(ocv)

    # artificially patch timestamp
    decoded_img.ts = img.ts
    assert decoded_img == img


def test_sharpness_barrier() -> None:
    # Mock images with known sharpness values, avoiding real data from disk
    sharpness_values = [0.3711, 0.3241, 0.3067, 0.2583, 0.3665]
    mock_images = []
    for sharp in sharpness_values:
        img = MagicMock()
        img.sharpness = sharp
        mock_images.append(img)

    # sharpness_barrier(20) -> 0.05s windows in virtual time. Subscription is at
    # t=200, so windows close at 200.05, 200.10, ... Items 1-4 land in the first
    # window, item 5 in the second.
    scheduler = TestScheduler()
    source = scheduler.create_hot_observable(
        ReactiveTest.on_next(200.01, mock_images[0]),
        ReactiveTest.on_next(200.02, mock_images[1]),
        ReactiveTest.on_next(200.03, mock_images[2]),
        ReactiveTest.on_next(200.04, mock_images[3]),
        ReactiveTest.on_next(200.06, mock_images[4]),
        ReactiveTest.on_completed(200.08),
    )

    results = scheduler.start(lambda: source.pipe(sharpness_barrier(20, scheduler=scheduler)))

    emitted = [m.value.value for m in results.messages if m.value.kind == "N"]
    assert len(emitted) == 2, f"Expected one emission per window, got {len(emitted)}"
    assert emitted[0].sharpness == 0.3711  # Sharpest of the 4 in the first window
    assert emitted[1].sharpness == 0.3665  # Only item in the second window


def test_jpeg_bytes_do_not_depend_on_the_pixel_layout(img: Image) -> None:
    # BGR and RGB go to libjpeg-turbo as they are (no to_rgb() copy per frame),
    # so the same picture must still encode to the same bytes either way.
    assert img.to_jpeg_bytes(quality=80) == img.to_rgb().to_jpeg_bytes(quality=80)
    gray = Image(data=img.to_opencv()[:, :, 0].copy(), format=ImageFormat.GRAY)
    assert gray.to_jpeg_bytes()[:2] == b"\xff\xd8"  # converts through to_rgb()
    rgba = Image(data=np.zeros((4, 6, 4), dtype=np.uint8), format=ImageFormat.RGBA)
    with pytest.warns(UserWarning):
        assert rgba.to_jpeg_bytes()[:2] == b"\xff\xd8"  # converts through to_rgb()


@pytest.mark.parametrize(("dtype", "encoding"), [(np.uint8, "rgb8"), (np.float32, "32FC3")])
def test_lcm_decode_skips_row_padding(dtype: type, encoding: str) -> None:
    rgb = np.arange(18, dtype=dtype).reshape(2, 3, 3)
    msg = LCMImage.lcm_decode(Image(rgb, format=ImageFormat.RGB).lcm_encode())
    msg.encoding = encoding
    msg.step = rgb[0].nbytes + 3
    msg.data = b"".join(row.tobytes() + b"\xde\xad\xbe" for row in rgb)
    msg.data_length = len(msg.data)

    decoded = Image.lcm_decode(msg.lcm_encode())
    assert decoded.data.flags["C_CONTIGUOUS"]
    np.testing.assert_array_equal(decoded.data, rgb, strict=True)
    assert decoded.to_bgr().shape == rgb.shape

    roundtripped = Image.lcm_decode(decoded.lcm_encode())
    np.testing.assert_array_equal(roundtripped.data, rgb, strict=True)
    assert not roundtripped.data.flags["WRITEABLE"]


@pytest.mark.parametrize(
    "fmt", [ImageFormat.RGB, ImageFormat.BGR, ImageFormat.RGBA, ImageFormat.BGRA]
)
def test_lcm_encode_requires_a_matching_color_encoding(fmt: ImageFormat) -> None:
    channels = 4 if fmt in (ImageFormat.RGBA, ImageFormat.BGRA) else 3
    image = Image(np.ones((2, 3, channels), dtype=np.uint16), format=fmt)
    with pytest.raises(ValueError, match="Unsupported LCM encoding"):
        image.lcm_encode()


@pytest.mark.parametrize(("height", "step"), [(-1, 9), (2, 1), (2, 12)])
def test_lcm_decode_rejects_malformed_layout(height: int, step: int) -> None:
    msg = LCMImage()
    msg.height, msg.width, msg.encoding, msg.step = height, 3, "rgb8", step
    msg.data = bytes(18 if height > 0 else 9)
    msg.data_length = len(msg.data)
    with pytest.raises(ValueError):
        Image.lcm_decode(msg.lcm_encode())
