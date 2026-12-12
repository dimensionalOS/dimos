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
import numpy as np
import pytest

from dimos.msgs.raw.vision_msgs.Detection2D import Detection2D
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.vision_msgs.Detection2DArray import Detection2DArray
from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg


@pytest.mark.parametrize(("wire_id", "expected"), [("--17", 0), ("camera-A", 0), ("42", 42)])
def test_decodes_external_track_ids(wire_id: str, expected: int) -> None:
    image = Image(data=np.zeros((2, 2, 3), dtype=np.uint8), format=ImageFormat.RGB)

    detection = Detection2DBBox.from_ros_detection2d(Detection2D(id=wire_id), image=image)

    assert detection.track_id == expected


def test_name_score_and_track_survive_the_wire() -> None:
    image = Image(data=np.zeros((48, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=12.5)
    detection = Detection2DBBox(
        bbox=(1.0, 2.0, 30.0, 40.0),
        track_id=-1,
        class_id=56,
        confidence=0.9,
        name="chair",
        ts=12.5,
        image=image,
    )
    message = ImageDetections2D(image=image, detections=[detection]).to_ros_detection2d_array()

    decoded = Detection2DArray.lcm_decode(message.lcm_encode())

    assert decoded.to_json() == [
        {"label": "chair", "score": 0.9, "bbox": {"cx": 15.5, "cy": 21.0, "w": 29.0, "h": 38.0}}
    ]
    (recovered,) = ImageDetections2D.from_ros_detection2d_array(image, decoded).detections
    assert (recovered.name, recovered.confidence, recovered.bbox) == ("chair", 0.9, detection.bbox)
    # -1 is a detection without a track. The wire has no numeric class id.
    assert (recovered.track_id, recovered.class_id) == (-1, -1)


@pytest.mark.self_hosted
def test_detection2d(detection2d) -> None:
    # def test_detection_basic_properties(detection2d):
    """Test basic detection properties."""
    assert detection2d.track_id == -1  # the default detector has no tracker
    assert detection2d.class_id >= 0
    assert 0.0 <= detection2d.confidence <= 1.0
    assert detection2d.name is not None
    assert detection2d.ts > 0

    # def test_bounding_box_format(detection2d):
    """Test bounding box format and validity."""
    bbox = detection2d.bbox
    assert len(bbox) == 4, "Bounding box should have 4 values"

    x1, y1, x2, y2 = bbox
    assert x2 > x1, "x2 should be greater than x1"
    assert y2 > y1, "y2 should be greater than y1"
    assert x1 >= 0, "x1 should be non-negative"
    assert y1 >= 0, "y1 should be non-negative"

    # def test_bbox_2d_volume(detection2d):
    """Test bounding box volume calculation."""
    volume = detection2d.bbox_2d_volume()
    assert volume > 0, "Bounding box volume should be positive"

    # Calculate expected volume
    x1, y1, x2, y2 = detection2d.bbox
    expected_volume = (x2 - x1) * (y2 - y1)
    assert volume == pytest.approx(expected_volume, abs=0.001)

    # def test_bbox_center_calculation(detection2d):
    """Test bounding box center calculation."""
    center_bbox = detection2d.get_bbox_center()
    assert len(center_bbox) == 4, "Center bbox should have 4 values"

    center_x, center_y, width, height = center_bbox
    x1, y1, x2, y2 = detection2d.bbox

    # Verify center calculations
    assert center_x == pytest.approx((x1 + x2) / 2.0, abs=0.001)
    assert center_y == pytest.approx((y1 + y2) / 2.0, abs=0.001)
    assert width == pytest.approx(x2 - x1, abs=0.001)
    assert height == pytest.approx(y2 - y1, abs=0.001)

    # def test_cropped_image(detection2d):
    """Test cropped image generation."""
    padding = 20
    cropped = detection2d.cropped_image(padding=padding)

    assert cropped is not None, "Cropped image should not be None"

    # The actual cropped image is (266, 191, 3)
    assert cropped.width == 191
    assert cropped.height == 266
    assert cropped.shape == (266, 191, 3)

    # def test_to_ros_bbox(detection2d):
    """Test ROS bounding box conversion."""
    ros_bbox = detection2d.to_ros_bbox()

    assert ros_bbox is not None
    assert hasattr(ros_bbox, "center")
    assert hasattr(ros_bbox, "size_x")
    assert hasattr(ros_bbox, "size_y")

    # Verify values match
    center_x, center_y, width, height = detection2d.get_bbox_center()
    assert ros_bbox.center.position.x == pytest.approx(center_x, abs=0.001)
    assert ros_bbox.center.position.y == pytest.approx(center_y, abs=0.001)
    assert ros_bbox.size_x == pytest.approx(width, abs=0.001)
    assert ros_bbox.size_y == pytest.approx(height, abs=0.001)


@pytest.mark.self_hosted
def test_sam_box_includes_the_last_mask_pixel() -> None:
    image = Image(data=np.zeros((8, 10, 3), dtype=np.uint8), format=ImageFormat.RGB)
    mask = np.zeros((8, 10), dtype=bool)
    mask[2:, 9] = True

    detection = Detection2DSeg.from_sam2_result(mask, 7, image)

    assert detection.is_valid()
    assert detection.cropped_image(padding=0).shape == (6, 1, 3)
