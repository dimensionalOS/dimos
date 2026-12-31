#!/usr/bin/env python3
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

from pathlib import Path

import numpy as np
import pytest

from dimos.msgs.sensor_msgs.CameraInfo import CalibrationProvider, CameraInfo

CALIBRATION = """\
image_width: 640
image_height: 376
camera_name: zed_webcam_single
camera_matrix:
  rows: 3
  cols: 3
  data: [379.45267, 0., 302.43516, 0., 380.67871, 228.00954, 0., 0., 1.]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [-0.309435, 0.092185, -0.009059, 0.003708, 0.000000]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1., 0., 0., 0., 1., 0., 0., 0., 1.]
projection_matrix:
  rows: 3
  cols: 4
  data: [291.12888, 0., 304.94086, 0., 0., 347.95022, 231.8885, 0., 0., 0., 1., 0.]
"""


@pytest.fixture
def calibration_dir(tmp_path: Path) -> Path:
    (tmp_path / "single_webcam.yaml").write_text(CALIBRATION)
    return tmp_path


def test_lcm_encode_decode() -> None:
    """Test LCM encode/decode preserves CameraInfo data."""
    print("Testing CameraInfo LCM encode/decode...")

    # Create test camera info with sample calibration data
    original = CameraInfo(
        height=480,
        width=640,
        distortion_model="plumb_bob",
        D=[-0.1, 0.05, 0.001, -0.002, 0.0],  # 5 distortion coefficients
        K=[
            500.0,
            0.0,
            320.0,  # fx, 0, cx
            0.0,
            500.0,
            240.0,  # 0, fy, cy
            0.0,
            0.0,
            1.0,
        ],  # 0, 0, 1
        R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        P=[
            500.0,
            0.0,
            320.0,
            0.0,  # fx, 0, cx, Tx
            0.0,
            500.0,
            240.0,
            0.0,  # 0, fy, cy, Ty
            0.0,
            0.0,
            1.0,
            0.0,
        ],  # 0, 0, 1, 0
        binning_x=2,
        binning_y=2,
        frame_id="camera_optical_frame",
        ts=1234567890.123456,
    )

    # Set ROI
    original.roi_x_offset = 100
    original.roi_y_offset = 50
    original.roi_height = 200
    original.roi_width = 300
    original.roi_do_rectify = True

    # Encode and decode
    binary_msg = original.lcm_encode()
    decoded = CameraInfo.lcm_decode(binary_msg)

    # Check basic properties
    assert original.height == decoded.height, (
        f"Height mismatch: {original.height} vs {decoded.height}"
    )
    assert original.width == decoded.width, f"Width mismatch: {original.width} vs {decoded.width}"
    print(f"✓ Image dimensions preserved: {decoded.width}x{decoded.height}")

    assert original.distortion_model == decoded.distortion_model, (
        f"Distortion model mismatch: '{original.distortion_model}' vs '{decoded.distortion_model}'"
    )
    print(f"✓ Distortion model preserved: '{decoded.distortion_model}'")

    # Check distortion coefficients
    assert len(original.D) == len(decoded.D), (
        f"D length mismatch: {len(original.D)} vs {len(decoded.D)}"
    )
    np.testing.assert_allclose(
        original.D, decoded.D, rtol=1e-9, atol=1e-9, err_msg="Distortion coefficients don't match"
    )
    print(f"✓ Distortion coefficients preserved: {len(decoded.D)} coefficients")

    # Check camera matrices
    np.testing.assert_allclose(
        original.K, decoded.K, rtol=1e-9, atol=1e-9, err_msg="K matrix doesn't match"
    )
    print("✓ Intrinsic matrix K preserved")

    np.testing.assert_allclose(
        original.R, decoded.R, rtol=1e-9, atol=1e-9, err_msg="R matrix doesn't match"
    )
    print("✓ Rectification matrix R preserved")

    np.testing.assert_allclose(
        original.P, decoded.P, rtol=1e-9, atol=1e-9, err_msg="P matrix doesn't match"
    )
    print("✓ Projection matrix P preserved")

    # Check binning
    assert original.binning_x == decoded.binning_x, (
        f"Binning X mismatch: {original.binning_x} vs {decoded.binning_x}"
    )
    assert original.binning_y == decoded.binning_y, (
        f"Binning Y mismatch: {original.binning_y} vs {decoded.binning_y}"
    )
    print(f"✓ Binning preserved: {decoded.binning_x}x{decoded.binning_y}")

    # Check ROI
    assert original.roi_x_offset == decoded.roi_x_offset, "ROI x_offset mismatch"
    assert original.roi_y_offset == decoded.roi_y_offset, "ROI y_offset mismatch"
    assert original.roi_height == decoded.roi_height, "ROI height mismatch"
    assert original.roi_width == decoded.roi_width, "ROI width mismatch"
    assert original.roi_do_rectify == decoded.roi_do_rectify, "ROI do_rectify mismatch"
    print("✓ ROI preserved")

    # Check metadata
    assert original.frame_id == decoded.frame_id, (
        f"Frame ID mismatch: '{original.frame_id}' vs '{decoded.frame_id}'"
    )
    print(f"✓ Frame ID preserved: '{decoded.frame_id}'")

    assert abs(original.ts - decoded.ts) < 1e-6, (
        f"Timestamp mismatch: {original.ts} vs {decoded.ts}"
    )
    print(f"✓ Timestamp preserved: {decoded.ts}")

    restamped = decoded.with_ts(42.25)
    assert restamped.ts == 42.25
    assert abs(decoded.ts - original.ts) < 1e-6
    assert restamped.roi_x_offset == original.roi_x_offset
    assert restamped.roi_y_offset == original.roi_y_offset
    assert restamped.roi_width == original.roi_width
    assert restamped.roi_height == original.roi_height
    assert restamped.roi_do_rectify == original.roi_do_rectify
    restamped.K[0] = 100.0
    assert decoded.K[0] == 500.0

    print("✓ LCM encode/decode test passed - all properties preserved!")


def test_numpy_matrix_operations() -> None:
    """Test numpy matrix getter/setter operations."""
    print("\nTesting numpy matrix operations...")

    camera_info = CameraInfo()

    # Test K matrix
    K = np.array([[525.0, 0.0, 319.5], [0.0, 525.0, 239.5], [0.0, 0.0, 1.0]])
    camera_info.set_K_matrix(K)
    K_retrieved = camera_info.get_K_matrix()
    np.testing.assert_allclose(K, K_retrieved, rtol=1e-9, atol=1e-9)
    print("✓ K matrix setter/getter works")

    # Test P matrix
    P = np.array([[525.0, 0.0, 319.5, 0.0], [0.0, 525.0, 239.5, 0.0], [0.0, 0.0, 1.0, 0.0]])
    camera_info.set_P_matrix(P)
    P_retrieved = camera_info.get_P_matrix()
    np.testing.assert_allclose(P, P_retrieved, rtol=1e-9, atol=1e-9)
    print("✓ P matrix setter/getter works")

    # Test R matrix
    R = np.eye(3)
    camera_info.set_R_matrix(R)
    R_retrieved = camera_info.get_R_matrix()
    np.testing.assert_allclose(R, R_retrieved, rtol=1e-9, atol=1e-9)
    print("✓ R matrix setter/getter works")

    # Test D coefficients
    D = np.array([-0.2, 0.1, 0.001, -0.002, 0.05])
    camera_info.set_D_coeffs(D)
    D_retrieved = camera_info.get_D_coeffs()
    np.testing.assert_allclose(D, D_retrieved, rtol=1e-9, atol=1e-9)
    print("✓ D coefficients setter/getter works")

    print("✓ All numpy matrix operations passed!")


def test_equality() -> None:
    """Test CameraInfo equality comparison."""
    print("\nTesting CameraInfo equality...")

    info1 = CameraInfo(
        height=480,
        width=640,
        distortion_model="plumb_bob",
        D=[-0.1, 0.05, 0.0, 0.0, 0.0],
        frame_id="camera1",
    )

    info2 = CameraInfo(
        height=480,
        width=640,
        distortion_model="plumb_bob",
        D=[-0.1, 0.05, 0.0, 0.0, 0.0],
        frame_id="camera1",
    )

    info3 = CameraInfo(
        height=720,
        width=1280,  # Different resolution
        distortion_model="plumb_bob",
        D=[-0.1, 0.05, 0.0, 0.0, 0.0],
        frame_id="camera1",
    )

    assert info1 == info2, "Identical CameraInfo objects should be equal"
    assert info1 != info3, "Different CameraInfo objects should not be equal"
    assert info1 != "not_camera_info", "CameraInfo should not equal non-CameraInfo object"

    print("✓ Equality comparison works correctly")


def test_camera_info_from_yaml(calibration_dir: Path) -> None:
    """Test loading CameraInfo from YAML file."""

    # Load CameraInfo from YAML
    camera_info = CameraInfo.from_yaml(str(calibration_dir / "single_webcam.yaml"))

    # Verify loaded values
    assert camera_info.width == 640
    assert camera_info.height == 376
    assert camera_info.distortion_model == "plumb_bob"
    assert camera_info.frame_id == "camera_optical"

    # Check camera matrix K
    K = camera_info.get_K_matrix()
    assert K.shape == (3, 3)
    assert np.isclose(K[0, 0], 379.45267)  # fx
    assert np.isclose(K[1, 1], 380.67871)  # fy
    assert np.isclose(K[0, 2], 302.43516)  # cx
    assert np.isclose(K[1, 2], 228.00954)  # cy

    # Check distortion coefficients
    D = camera_info.get_D_coeffs()
    assert len(D) == 5
    assert np.isclose(D[0], -0.309435)

    # Check projection matrix P
    P = camera_info.get_P_matrix()
    assert P.shape == (3, 4)
    assert np.isclose(P[0, 0], 291.12888)

    print("✓ CameraInfo loaded successfully from YAML file")


def test_calibration_provider(calibration_dir: Path) -> None:
    """Test CalibrationProvider lazy loading of YAML files."""
    # Create CalibrationProvider instance
    Calibrations = CalibrationProvider(calibration_dir)

    # Test lazy loading of single_webcam.yaml using snake_case
    camera_info = Calibrations.single_webcam
    assert isinstance(camera_info, CameraInfo)
    assert camera_info.width == 640
    assert camera_info.height == 376

    # Test PascalCase access to same calibration
    camera_info2 = Calibrations.SingleWebcam
    assert isinstance(camera_info2, CameraInfo)
    assert camera_info2.width == 640
    assert camera_info2.height == 376

    # Test caching - both access methods should return same object
    assert camera_info is camera_info2  # Same object reference

    # Test __dir__ lists available calibrations in both cases
    available = dir(Calibrations)
    assert "single_webcam" in available
    assert "SingleWebcam" in available

    print("✓ CalibrationProvider test passed with both naming conventions!")
