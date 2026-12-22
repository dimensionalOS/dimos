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

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from dimos.visualization.rerun.renderer import RerunData

# Import LCM types
import numpy as np
from pydantic import GetCoreSchemaHandler
from pydantic_core import core_schema

from dimos.msgs.helpers import needs_rerun
from dimos.msgs.raw.sensor_msgs.CameraInfo import CameraInfo as LCMCameraInfo
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.types.timestamped import Timestamped


class CameraInfo(Timestamped):
    """Camera calibration information message."""

    msg_name = "sensor_msgs.CameraInfo"

    def __init__(
        self,
        height: int = 0,
        width: int = 0,
        distortion_model: str = "",
        D: list[float] | None = None,
        K: list[float] | None = None,
        R: list[float] | None = None,
        P: list[float] | None = None,
        binning_x: int = 0,
        binning_y: int = 0,
        frame_id: str = "",
        ts: float | None = None,
    ) -> None:
        """Initialize CameraInfo.

        Args:
            height: Image height
            width: Image width
            distortion_model: Name of distortion model (e.g., "plumb_bob")
            D: Distortion coefficients
            K: 3x3 intrinsic camera matrix
            R: 3x3 rectification matrix
            P: 3x4 projection matrix
            binning_x: Horizontal binning
            binning_y: Vertical binning
            frame_id: Frame ID
            ts: Timestamp
        """
        self.ts = ts if ts is not None else time.time()
        self.frame_id = frame_id
        self.height = height
        self.width = width
        self.distortion_model = distortion_model

        # Initialize distortion coefficients
        self.D = D if D is not None else []

        # Initialize 3x3 intrinsic camera matrix (row-major)
        self.K = K if K is not None else [0.0] * 9

        # Initialize 3x3 rectification matrix (row-major)
        self.R = R if R is not None else [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

        # Initialize 3x4 projection matrix (row-major)
        self.P = P if P is not None else [0.0] * 12

        self.binning_x = binning_x
        self.binning_y = binning_y

        # Region of interest (not used in basic implementation)
        self.roi_x_offset = 0
        self.roi_y_offset = 0
        self.roi_height = 0
        self.roi_width = 0
        self.roi_do_rectify = False

    @classmethod
    def __get_pydantic_core_schema__(
        cls, source: Any, handler: GetCoreSchemaHandler
    ) -> core_schema.CoreSchema:
        """As a config field: from an instance or its dict, dumped as that dict."""
        return core_schema.no_info_plain_validator_function(
            lambda v: v if isinstance(v, cls) else cls(**v),
            serialization=core_schema.plain_serializer_function_ser_schema(cls.to_dict),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame_id": self.frame_id,
            "height": self.height,
            "width": self.width,
            "distortion_model": self.distortion_model,
            "D": list(self.D),
            "K": list(self.K),
            "R": list(self.R),
            "P": list(self.P),
            "binning_x": self.binning_x,
            "binning_y": self.binning_y,
        }

    @classmethod
    def from_intrinsics(
        cls,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        width: int,
        height: int,
        frame_id: str = "",
    ) -> CameraInfo:
        """Create CameraInfo from pinhole intrinsics (no distortion).

        Args:
            fx: Focal length x (pixels)
            fy: Focal length y (pixels)
            cx: Principal point x (pixels)
            cy: Principal point y (pixels)
            width: Image width
            height: Image height
            frame_id: Frame ID
        """
        return cls(
            height=height,
            width=width,
            distortion_model="plumb_bob",
            D=[0.0, 0.0, 0.0, 0.0, 0.0],
            K=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
            P=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame_id=frame_id,
        )

    @classmethod
    def from_fov(
        cls,
        fov_deg: float,
        width: int,
        height: int,
        axis: str = "vertical",
        frame_id: str = "",
    ) -> CameraInfo:
        """Create CameraInfo from field of view and image dimensions.

        Args:
            fov_deg: Field of view in degrees along ``axis``
            width: Image width (pixels)
            height: Image height (pixels)
            axis: Which image axis ``fov_deg`` refers to ("vertical" or "horizontal")
            frame_id: Frame ID
        """
        fov_rad = math.radians(fov_deg)
        if axis == "vertical":
            f = (height / 2) / math.tan(fov_rad / 2)
        elif axis == "horizontal":
            f = (width / 2) / math.tan(fov_rad / 2)
        else:
            raise ValueError(f"axis must be 'vertical' or 'horizontal', got {axis!r}")
        return cls.from_intrinsics(
            fx=f,
            fy=f,
            cx=width / 2.0,
            cy=height / 2.0,
            width=width,
            height=height,
            frame_id=frame_id,
        )

    def with_ts(self, ts: float) -> CameraInfo:
        """Return a copy of this CameraInfo with the given timestamp.

        Args:
            ts: New timestamp

        Returns:
            New CameraInfo instance with updated timestamp
        """
        return CameraInfo(
            height=self.height,
            width=self.width,
            distortion_model=self.distortion_model,
            D=self.D.copy(),
            K=self.K.copy(),
            R=self.R.copy(),
            P=self.P.copy(),
            binning_x=self.binning_x,
            binning_y=self.binning_y,
            frame_id=self.frame_id,
            ts=ts,
        )

    @classmethod
    def from_yaml(cls, yaml_file: str, frame_id: str = "camera_optical") -> CameraInfo:
        """Create CameraInfo from YAML file.

        Args:
            yaml_file: Path to YAML file containing camera calibration data
            frame_id: Optical frame the intrinsics apply to; must match the
                ``Image.frame_id`` published for that camera

        Returns:
            CameraInfo instance with loaded calibration data
        """
        import yaml

        with open(yaml_file) as f:
            data = yaml.safe_load(f)

        # Extract basic parameters
        width = data.get("image_width", 0)
        height = data.get("image_height", 0)
        distortion_model = data.get("distortion_model", "")

        # Extract matrices
        camera_matrix = data.get("camera_matrix", {})
        K = camera_matrix.get("data", [0.0] * 9)

        distortion_coeffs = data.get("distortion_coefficients", {})
        D = distortion_coeffs.get("data", [])

        rect_matrix = data.get("rectification_matrix", {})
        R = rect_matrix.get("data", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])

        proj_matrix = data.get("projection_matrix", {})
        P = proj_matrix.get("data", [0.0] * 12)

        # Create CameraInfo instance
        return cls(
            height=height,
            width=width,
            distortion_model=distortion_model,
            D=D,
            K=K,
            R=R,
            P=P,
            frame_id=frame_id,
        )

    def get_K_matrix(self) -> np.ndarray:
        """Get intrinsic matrix as numpy array."""
        return np.array(self.K, dtype=np.float64).reshape(3, 3)

    def get_P_matrix(self) -> np.ndarray:
        """Get projection matrix as numpy array."""
        return np.array(self.P, dtype=np.float64).reshape(3, 4)

    def get_R_matrix(self) -> np.ndarray:
        """Get rectification matrix as numpy array."""
        return np.array(self.R, dtype=np.float64).reshape(3, 3)

    def get_D_coeffs(self) -> np.ndarray:
        """Get distortion coefficients as numpy array."""
        return np.array(self.D, dtype=np.float64)

    def set_K_matrix(self, K: np.ndarray):  # type: ignore[no-untyped-def]
        """Set intrinsic matrix from numpy array."""
        if K.shape != (3, 3):
            raise ValueError(f"K matrix must be 3x3, got {K.shape}")
        self.K = K.flatten().tolist()

    def set_P_matrix(self, P: np.ndarray):  # type: ignore[no-untyped-def]
        """Set projection matrix from numpy array."""
        if P.shape != (3, 4):
            raise ValueError(f"P matrix must be 3x4, got {P.shape}")
        self.P = P.flatten().tolist()

    def set_R_matrix(self, R: np.ndarray):  # type: ignore[no-untyped-def]
        """Set rectification matrix from numpy array."""
        if R.shape != (3, 3):
            raise ValueError(f"R matrix must be 3x3, got {R.shape}")
        self.R = R.flatten().tolist()

    def set_D_coeffs(self, D: np.ndarray) -> None:
        """Set distortion coefficients from numpy array."""
        self.D = D.flatten().tolist()

    def lcm_encode(self) -> bytes:
        """Convert to LCM CameraInfo message."""
        msg = LCMCameraInfo()

        # Header
        msg.header = Header()
        msg.header.seq = 0
        msg.header.frame_id = self.frame_id
        msg.header.stamp.sec = int(self.ts)
        msg.header.stamp.nsec = int((self.ts - int(self.ts)) * 1e9)

        # Image dimensions
        msg.height = self.height
        msg.width = self.width

        # Distortion model
        msg.distortion_model = self.distortion_model

        # Distortion coefficients
        msg.D_length = len(self.D)
        msg.D = self.D

        # Camera matrices (all stored as row-major)
        msg.K = self.K
        msg.R = self.R
        msg.P = self.P

        # Binning
        msg.binning_x = self.binning_x
        msg.binning_y = self.binning_y

        # ROI
        msg.roi.x_offset = self.roi_x_offset
        msg.roi.y_offset = self.roi_y_offset
        msg.roi.height = self.roi_height
        msg.roi.width = self.roi_width
        msg.roi.do_rectify = self.roi_do_rectify

        return msg.lcm_encode()  # type: ignore[no-any-return]

    @classmethod
    def lcm_decode(cls, data: bytes) -> CameraInfo:
        """Decode from LCM CameraInfo bytes."""
        msg = LCMCameraInfo.lcm_decode(data)

        # Extract timestamp
        ts = msg.header.stamp.sec + msg.header.stamp.nsec / 1e9 if hasattr(msg, "header") else None

        camera_info = cls(
            height=msg.height,
            width=msg.width,
            distortion_model=msg.distortion_model,
            D=list(msg.D) if msg.D_length > 0 else [],
            K=list(msg.K),
            R=list(msg.R),
            P=list(msg.P),
            binning_x=msg.binning_x,
            binning_y=msg.binning_y,
            frame_id=msg.header.frame_id if hasattr(msg, "header") else "",
            ts=ts,
        )

        # Set ROI if present
        if hasattr(msg, "roi"):
            camera_info.roi_x_offset = msg.roi.x_offset
            camera_info.roi_y_offset = msg.roi.y_offset
            camera_info.roi_height = msg.roi.height
            camera_info.roi_width = msg.roi.width
            camera_info.roi_do_rectify = msg.roi.do_rectify

        return camera_info

    def __repr__(self) -> str:
        """String representation."""
        return (
            f"CameraInfo(height={self.height}, width={self.width}, "
            f"distortion_model='{self.distortion_model}', "
            f"frame_id='{self.frame_id}', ts={self.ts})"
        )

    def __str__(self) -> str:
        """Human-readable string."""
        return (
            f"CameraInfo:\n"
            f"  Resolution: {self.width}x{self.height}\n"
            f"  Distortion model: {self.distortion_model}\n"
            f"  Frame ID: {self.frame_id}\n"
            f"  Binning: {self.binning_x}x{self.binning_y}"
        )

    def __eq__(self, other) -> bool:  # type: ignore[no-untyped-def]
        """Check if two CameraInfo messages are equal."""
        if not isinstance(other, CameraInfo):
            return False

        return (
            self.height == other.height
            and self.width == other.width
            and self.distortion_model == other.distortion_model
            and self.D == other.D
            and self.K == other.K
            and self.R == other.R
            and self.P == other.P
            and self.binning_x == other.binning_x
            and self.binning_y == other.binning_y
            and self.frame_id == other.frame_id
        )

    @needs_rerun
    def to_rerun(
        self,
        image_plane_distance: float = 1.0,
        # These are defaults for a typical RGB camera with a known transform
        #
        # TODO this should be done by the actual emitting modules,
        # they know the camera image topic, spatial relationships etc
        #
        # Poor CameraInfo class has no idea on this
        # We just provide the parameters here for convenience in case your
        # module doesn't implement this correctly
        image_topic: str | None = None,
        optical_frame: str | None = None,
    ) -> RerunData:
        """Convert to Rerun Pinhole archetype for camera frustum visualization.

        Args:
            image_plane_distance: Distance to draw the image plane in the frustum

        Returns:
            rr.Pinhole archetype for logging to Rerun
        """
        import rerun as rr

        # Extract intrinsics from K matrix
        # K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]
        fx, fy = self.K[0], self.K[4]
        cx, cy = self.K[2], self.K[5]

        pinhole_kwargs: dict[str, Any] = {
            "focal_length": [fx, fy],
            "principal_point": [cx, cy],
            "width": self.width,
            "height": self.height,
            "image_plane_distance": image_plane_distance,
        }

        # If no image topic is specified, We don't know which Image this CameraInfo refers to
        # return just the pinhole
        if not image_topic:
            return rr.Pinhole(**pinhole_kwargs)

        return [(image_topic, self.to_rerun_pinhole(image_plane_distance, optical_frame))]

    @needs_rerun
    def to_rerun_pinhole(
        self, image_plane_distance: float = 1.0, optical_frame: str | None = None
    ) -> Any:
        """The Pinhole to log on this camera's image entity, parented to its optical frame."""
        import rerun as rr

        fx, fy = self.K[0], self.K[4]
        cx, cy = self.K[2], self.K[5]
        # Re-parent the image entity here rather than with a separate
        # Transform3D, which would give it a second parent and lose the frustum.
        frame = optical_frame or self.frame_id
        return rr.Pinhole(
            focal_length=[fx, fy],
            principal_point=[cx, cy],
            width=self.width,
            height=self.height,
            image_plane_distance=image_plane_distance,
            parent_frame=f"tf#/{frame}" if frame else None,
        )


class CalibrationProvider:
    """Provides lazy-loaded access to camera calibration YAML files in a directory."""

    def __init__(self, calibration_dir) -> None:  # type: ignore[no-untyped-def]
        """Initialize with a directory containing calibration YAML files.

        Args:
            calibration_dir: Path to directory containing .yaml calibration files
        """
        from pathlib import Path

        self._calibration_dir = Path(calibration_dir)
        self._cache = {}  # type: ignore[var-annotated]

    def _to_snake_case(self, name: str) -> str:
        """Convert PascalCase to snake_case."""
        import re

        # Insert underscore before capital letters (except first char)
        s1 = re.sub("(.)([A-Z][a-z]+)", r"\1_\2", name)
        # Insert underscore before capital letter followed by lowercase
        return re.sub("([a-z0-9])([A-Z])", r"\1_\2", s1).lower()

    def _find_yaml_file(self, name: str):  # type: ignore[no-untyped-def]
        """Find YAML file matching the given name (tries both snake_case and exact match).

        Args:
            name: Attribute name to look for

        Returns:
            Path to YAML file if found, None otherwise
        """
        # Try exact match first
        yaml_file = self._calibration_dir / f"{name}.yaml"
        if yaml_file.exists():
            return yaml_file

        # Try snake_case conversion for PascalCase names
        snake_name = self._to_snake_case(name)
        if snake_name != name:
            yaml_file = self._calibration_dir / f"{snake_name}.yaml"
            if yaml_file.exists():
                return yaml_file

        return None

    def __getattr__(self, name: str) -> CameraInfo:
        """Load calibration YAML file on first access.

        Supports both snake_case and PascalCase attribute names.
        For example, both 'single_webcam' and 'SingleWebcam' will load 'single_webcam.yaml'.

        Args:
            name: Attribute name (can be PascalCase or snake_case)

        Returns:
            CameraInfo object loaded from the YAML file

        Raises:
            AttributeError: If no matching YAML file exists
        """
        # Check cache first
        if name in self._cache:
            return self._cache[name]  # type: ignore[no-any-return]

        # Also check if the snake_case version is cached (for PascalCase access)
        snake_name = self._to_snake_case(name)
        if snake_name != name and snake_name in self._cache:
            return self._cache[snake_name]  # type: ignore[no-any-return]

        # Find matching YAML file
        yaml_file = self._find_yaml_file(name)
        if not yaml_file:
            raise AttributeError(f"No calibration file found for: {name}")

        # Load and cache the CameraInfo
        camera_info = CameraInfo.from_yaml(str(yaml_file))

        # Cache both the requested name and the snake_case version
        self._cache[name] = camera_info
        if snake_name != name:
            self._cache[snake_name] = camera_info

        return camera_info

    def __dir__(self):  # type: ignore[no-untyped-def]
        """List available calibrations in both snake_case and PascalCase."""
        calibrations = []
        if self._calibration_dir.exists() and self._calibration_dir.is_dir():
            yaml_files = self._calibration_dir.glob("*.yaml")
            for f in yaml_files:
                stem = f.stem
                calibrations.append(stem)
                # Add PascalCase version
                pascal = "".join(word.capitalize() for word in stem.split("_"))
                if pascal != stem:
                    calibrations.append(pascal)
        return calibrations
