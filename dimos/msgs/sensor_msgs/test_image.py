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


@pytest.mark.parametrize(("dtype", "encoding"), [(np.uint8, "rgb8"), (np.float32, "32FC3")])
def test_lcm_decode_skips_row_padding(dtype: type, encoding: str) -> None:
    rgb = np.arange(18, dtype=dtype).reshape(2, 3, 3)
    image = Image(rgb, format=ImageFormat.RGB, frame_id="camera", ts=12.5)
    msg = LCMImage.lcm_decode(image.lcm_encode())
    msg.encoding = encoding
    msg.step = rgb[0].nbytes + 3
    little = rgb.astype(rgb.dtype.newbyteorder("<"), copy=False)
    msg.data = b"".join(row.tobytes() + b"\xde\xad\xbe" for row in little)
    msg.data_length = len(msg.data)

    decoded = Image.lcm_decode(msg.lcm_encode())
    assert decoded.data.flags.c_contiguous
    np.testing.assert_array_equal(decoded.data, rgb, strict=True)
    np.testing.assert_array_equal(decoded.to_bgr().data, rgb[..., ::-1], strict=True)

    wire = decoded.lcm_encode()
    packed = LCMImage.lcm_decode(wire)
    assert (packed.encoding, packed.step) == (encoding, rgb[0].nbytes)
    assert packed.data == little.tobytes()
    assert not packed.is_bigendian
    roundtripped = Image.lcm_decode(wire)
    assert roundtripped == image
    np.testing.assert_array_equal(roundtripped.data, rgb, strict=True)
    if little.dtype.isnative:
        assert not roundtripped.data.flags.writeable


@pytest.mark.parametrize(
    ("is_bigendian", "step", "raw"),
    [
        (True, 3, b"\x00\x01\xff\x00\x02\xee"),
        (True, 2, b"\x00\x01\x00\x02"),
        (False, 3, b"\x01\x00\xff\x02\x00\xee"),
    ],
)
def test_lcm_decode_honors_big_endian_mono16(is_bigendian: bool, step: int, raw: bytes) -> None:
    msg = LCMImage(height=2, width=1, encoding="mono16", step=step, is_bigendian=is_bigendian)
    msg.data, msg.data_length = raw, len(raw)

    decoded = Image.lcm_decode(msg.lcm_encode())
    expected = np.array([[1], [2]], dtype=np.uint16)
    assert decoded.format == ImageFormat.GRAY16
    assert decoded.data.flags.c_contiguous
    np.testing.assert_array_equal(decoded.data, expected, strict=True)

    wire = decoded.lcm_encode()
    packed = LCMImage.lcm_decode(wire)
    assert (packed.step, packed.is_bigendian, packed.data) == (2, 0, b"\x01\x00\x02\x00")
    roundtripped = Image.lcm_decode(wire)
    np.testing.assert_array_equal(roundtripped.data, expected, strict=True)
    if np.little_endian:
        assert not roundtripped.data.flags.writeable


def test_lcm_decode_honors_big_endian_padded_float_rgb() -> None:
    rgb = np.arange(18, dtype=np.float32).reshape(2, 3, 3) - 0.25
    msg = LCMImage(height=2, width=3, encoding="32FC3", step=39, is_bigendian=True)
    msg.data = b"".join(row.astype(">f4").tobytes() + b"\xde\xad\xbe" for row in rgb)
    msg.data_length = len(msg.data)

    decoded = Image.lcm_decode(msg.lcm_encode())
    assert decoded.format == ImageFormat.RGB
    assert decoded.data.flags.c_contiguous
    np.testing.assert_array_equal(decoded.data, rgb, strict=True)
    packed = LCMImage.lcm_decode(decoded.lcm_encode())
    assert packed.encoding == "32FC3" and not packed.is_bigendian
    assert packed.data == rgb.astype("<f4").tobytes()


def test_lcm_padded_rgba_reencodes_a_cropped_view() -> None:
    pixels = np.arange(24, dtype=np.uint8).reshape(2, 3, 4)
    msg = LCMImage(height=2, width=3, encoding="rgba8", step=13)
    msg.data = b"".join(row.tobytes() + b"\xff" for row in pixels)
    msg.data_length = len(msg.data)
    decoded = Image.lcm_decode(msg.lcm_encode())
    assert decoded.format == ImageFormat.RGBA
    np.testing.assert_array_equal(decoded.data, pixels, strict=True)
    cropped = decoded.crop(1, 0, 2, 2)
    packed = LCMImage.lcm_decode(cropped.lcm_encode())
    assert (packed.encoding, packed.step, packed.data) == ("rgba8", 8, pixels[:, 1:].tobytes())


@pytest.mark.parametrize(
    "fmt", [ImageFormat.RGB, ImageFormat.BGR, ImageFormat.RGBA, ImageFormat.BGRA]
)
def test_lcm_encode_requires_a_matching_color_encoding(fmt: ImageFormat) -> None:
    channels = 4 if fmt in (ImageFormat.RGBA, ImageFormat.BGRA) else 3
    image = Image(np.ones((2, 3, channels), dtype=np.uint16), format=fmt)
    with pytest.raises(ValueError, match="Unsupported LCM encoding"):
        image.lcm_encode()


@pytest.mark.parametrize(
    ("shape", "dtype", "fmt"),
    [
        ((2, 2, 4), np.uint8, ImageFormat.RGB),
        ((2, 2, 3), np.uint8, ImageFormat.RGBA),
        ((2, 2), np.uint8, ImageFormat.RGB),
        ((2, 2, 3), np.uint8, ImageFormat.GRAY),
        ((2, 2, 4), np.float32, ImageFormat.RGB),
    ],
)
def test_lcm_encode_rejects_mismatched_channel_count(
    shape: tuple[int, ...], dtype: type, fmt: ImageFormat
) -> None:
    image = Image(np.zeros(shape, dtype=dtype), format=fmt)
    with pytest.raises(ValueError, match="channel"):
        image.lcm_encode()


def test_lcm_encode_rejects_wrong_gray16_dtype_and_normalizes_big_endian() -> None:
    with pytest.raises(ValueError, match="Unsupported LCM encoding"):
        Image(np.zeros((2, 2), dtype=np.uint8), format=ImageFormat.GRAY16).lcm_encode()

    be_gray = Image(np.array([[1, 0], [2, 0]], dtype=">u2")[:, :1], format=ImageFormat.GRAY16)
    wire = be_gray.lcm_encode()
    packed = LCMImage.lcm_decode(wire)
    assert (packed.encoding, packed.step, packed.is_bigendian) == ("mono16", 2, 0)
    assert packed.data == b"\x01\x00\x02\x00"
    np.testing.assert_array_equal(
        Image.lcm_decode(wire).data, np.array([[1], [2]], dtype=np.uint16), strict=True
    )


@pytest.mark.parametrize(
    ("height", "width", "step", "declared", "actual"),
    [
        (-1, 3, 9, 9, 9),
        (2, -1, 9, 18, 18),
        (2, 3, 1, 18, 18),
        (2, 3, 8, 16, 16),
        (2, 3, 12, 18, 18),
        (2, 3, 12, 24, 21),  # All pixels are present, but the final padding is missing.
        (2, 3, 12, 25, 24),  # A short read can still yield exactly height * step bytes.
        (2, 3, 9, 19, 19),
    ],
)
def test_lcm_decode_rejects_malformed_layout(
    height: int, width: int, step: int, declared: int, actual: int
) -> None:
    msg = LCMImage(height=height, width=width, encoding="rgb8", step=step)
    msg.data, msg.data_length = bytes(actual), declared
    with pytest.raises(ValueError, match="Invalid image layout"):
        Image.lcm_decode(msg.lcm_encode())


@pytest.mark.parametrize("shape", [(0, 3), (2, 0), (2, 3)])
def test_lcm_single_channel_layout(shape: tuple[int, int]) -> None:
    pixels = np.zeros(shape, dtype=np.uint16)
    image = Image(pixels[..., None], format=ImageFormat.GRAY)
    wire = image.lcm_encode()
    packed = LCMImage.lcm_decode(wire)
    assert (packed.encoding, packed.step) == ("mono16", shape[1] * 2)
    assert packed.data_length == pixels.nbytes
    decoded = Image.lcm_decode(wire)
    assert decoded.format == ImageFormat.GRAY16
    np.testing.assert_array_equal(decoded.data, pixels, strict=True)


def test_lcm_jpeg_bypasses_raw_row_validation() -> None:
    image = Image(np.zeros((8, 8, 3), dtype=np.uint8), format=ImageFormat.RGB)
    wire = image.lcm_jpeg_encode()
    assert LCMImage.lcm_decode(wire).step == 0
    decoded = Image.lcm_decode(wire)
    assert decoded.format == ImageFormat.RGB
    np.testing.assert_array_equal(decoded.data, image.data, strict=True)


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
