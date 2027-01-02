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

import pytest

from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.detectors.person.yolo import YoloPersonDetector
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.person import Detection2DPerson
from dimos.utils.data import get_data

pytestmark = pytest.mark.self_hosted


@pytest.fixture(scope="session")
def people(person_detector, test_image):
    return person_detector.process_image(test_image)


@pytest.fixture(scope="session")
def person(people):
    return people[0]


def test_person_detection(people) -> None:
    """Test that we can detect people with pose keypoints."""
    assert len(people) > 0

    # Check first person
    person = people[0]
    assert isinstance(person, Detection2DPerson)
    assert person.confidence > 0
    assert len(person.bbox) == 4  # bbox is now a tuple
    assert person.keypoints.shape == (17, 2)
    assert person.keypoint_scores.shape == (17,)


def test_person_properties(people) -> None:
    """Test Detection2DPerson object properties and methods."""
    person = people[0]

    # Test bounding box properties
    assert person.width > 0
    assert person.height > 0
    assert len(person.center) == 2

    # Test keypoint access
    nose_xy, nose_conf = person.get_keypoint("nose")
    assert nose_xy.shape == (2,)
    assert 0 <= nose_conf <= 1

    # Test visible keypoints
    visible = person.get_visible_keypoints(threshold=0.5)
    assert len(visible) > 0
    assert all(isinstance(name, str) for name, _, _ in visible)
    assert all(xy.shape == (2,) for _, xy, _ in visible)
    assert all(0 <= conf <= 1 for _, _, conf in visible)


def test_person_normalized_coords(people) -> None:
    """Test normalized coordinates if available."""
    person = people[0]

    if person.keypoints_normalized is not None:
        assert person.keypoints_normalized.shape == (17, 2)
        # Check all values are in 0-1 range
        assert (person.keypoints_normalized >= 0).all()
        assert (person.keypoints_normalized <= 1).all()

    if person.bbox_normalized is not None:
        assert person.bbox_normalized.shape == (4,)
        assert (person.bbox_normalized >= 0).all()
        assert (person.bbox_normalized <= 1).all()


def test_multiple_people(people) -> None:
    """Test that multiple people can be detected."""
    print(f"\nDetected {len(people)} people in test image")

    for i, person in enumerate(people[:3]):  # Show first 3
        print(f"\nPerson {i}:")
        print(f"  Confidence: {person.confidence:.3f}")
        print(f"  Size: {person.width:.1f} x {person.height:.1f}")

        visible = person.get_visible_keypoints(threshold=0.8)
        print(f"  High-confidence keypoints (>0.8): {len(visible)}")
        for name, xy, conf in visible[:5]:
            print(f"    {name}: ({xy[0]:.1f}, {xy[1]:.1f}) conf={conf:.3f}")


def test_image_detections2d_structure(people) -> None:
    """Test that process_image returns ImageDetections2D."""
    assert isinstance(people, ImageDetections2D)
    assert len(people.detections) > 0
    assert all(isinstance(d, Detection2DPerson) for d in people.detections)


def test_invalid_keypoint(test_image) -> None:
    """Test error handling for invalid keypoint names."""
    # Create a dummy Detection2DPerson
    import numpy as np

    person = Detection2DPerson(
        # Detection2DBBox fields
        bbox=(0.0, 0.0, 100.0, 100.0),
        track_id=0,
        class_id=0,
        confidence=0.9,
        name="person",
        ts=test_image.ts,
        image=test_image,
        # Detection2DPerson fields
        keypoints=np.zeros((17, 2)),
        keypoint_scores=np.zeros(17),
    )

    with pytest.raises(ValueError):
        person.get_keypoint("invalid_keypoint")


def test_person_ros_confidence() -> None:
    """Test that Detection2DPerson preserves confidence when converting to ROS format."""

    # Load test image
    image_path = get_data("b8cf30439b41033ccb04b09b9fc8388d/cafe.jpg")
    image = Image.from_file(image_path)

    # Run pose detection
    detector = YoloPersonDetector(device="cpu")
    detections = detector.process_image(image)

    # Find a Detection2DPerson (should have at least one person in cafe.jpg)
    person_detections = [
        detection for detection in detections.detections if isinstance(detection, Detection2DPerson)
    ]
    assert len(person_detections) > 0, "No person detections found in cafe.jpg"

    # Test each person detection
    for person_det in person_detections:
        original_confidence = person_det.confidence
        assert 0.0 <= original_confidence <= 1.0, "Confidence should be between 0 and 1"

        # Convert to ROS format
        ros_det = person_det.to_ros_detection2d()

        # Extract confidence from ROS message
        assert len(ros_det.results) > 0, "ROS detection should have results"
        ros_confidence = ros_det.results[0].hypothesis.score

        # Verify confidence is preserved (allow small floating point tolerance)
        assert original_confidence == pytest.approx(ros_confidence, abs=0.001), (
            f"Confidence mismatch: {original_confidence} != {ros_confidence}"
        )

        print("\nSuccessfully preserved confidence in ROS conversion for Detection2DPerson:")
        print(f"  Original confidence: {original_confidence:.3f}")
        print(f"  ROS confidence: {ros_confidence:.3f}")
        print(f"  Track ID: {person_det.track_id}")
        print(f"  Visible keypoints: {len(person_det.get_visible_keypoints(threshold=0.3))}/17")
