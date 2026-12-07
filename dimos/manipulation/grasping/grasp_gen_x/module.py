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

"""Import-safe DimOS adapter for GraspGenX grasp proposals."""

from __future__ import annotations

from typing import Annotated, Any, Literal, TypeAlias

import numpy as np
from pydantic import Field, FiniteFloat, field_validator

from dimos.core.core import rpc
from dimos.experimental.isolated_python.module import (
    IsolatedPythonModule,
    IsolatedPythonModuleConfig,
)
from dimos.manipulation.grasping.grasp_generator_module import GraspFloor, GraspGeneratorModule
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.service.spec import BaseConfig

GRASPGENX_MODEL_REPO = "adithyamurali/GraspGenXModel"
GRASPGENX_MODEL_REVISION = "7c834043c11a11417e31d6d5ea9355801e40a2c1"
GRASPGENX_MODEL_VERSION = "release"

BoundedExtent = Annotated[FiniteFloat, Field(gt=0.0, le=0.5)]
BoundedOffset = Annotated[FiniteFloat, Field(ge=-0.5, le=0.5)]
PositiveCount = Annotated[int, Field(gt=0, strict=True)]
SweepExtents: TypeAlias = tuple[BoundedExtent, BoundedExtent, BoundedExtent]
SweepOffset: TypeAlias = tuple[BoundedOffset, BoundedOffset, BoundedOffset]
Vector4: TypeAlias = tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat]
RigidTransform: TypeAlias = tuple[Vector4, Vector4, Vector4, Vector4]
GripperFamily: TypeAlias = Literal["parallel_2f", "revolute_2f", "revolute_3f"]

IDENTITY_TRANSFORM: RigidTransform = (
    (1.0, 0.0, 0.0, 0.0),
    (0.0, 1.0, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.0),
    (0.0, 0.0, 0.0, 1.0),
)


class SweepVolumeGripperConfig(BaseConfig):
    """Axis-aligned open and half-open sweep-volume description."""

    extents_open: SweepExtents
    offset_open: SweepOffset
    extents_half_open: SweepExtents
    offset_half_open: SweepOffset
    fingertip_depth: BoundedExtent
    family: GripperFamily = "parallel_2f"


class GraspGenXConfig(IsolatedPythonModuleConfig):
    """GraspGenX deployment settings, serializable by DimOS blueprints."""

    gripper: SweepVolumeGripperConfig
    grasp_frame_to_tcp: RigidTransform = IDENTITY_TRANSFORM
    # How many grasps the model samples per call. More costs more GPU time.
    num_samples: PositiveCount = 500
    # How many grasps a call returns at most, best score first.
    max_candidates: PositiveCount = 100
    # The surface the robot stands on; set, no grasp sends the fingertips into it.
    floor: GraspFloor | None = None
    # The tool tip's orientation (x, y, z, w) the arm is most at ease in, e.g. at its
    # home pose. A parallel gripper holds a grasp either way round; set, each grasp
    # comes the way round that is nearer this.
    preferred_orientation: tuple[float, float, float, float] | None = None

    # Relational matrix properties cannot be expressed through scalar Field constraints.
    @field_validator("grasp_frame_to_tcp")
    @classmethod
    def _validate_rigid_transform(cls, value: RigidTransform) -> RigidTransform:
        matrix = np.asarray(value, dtype=float)
        if not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-7):
            raise ValueError("grasp_frame_to_tcp must be homogeneous")
        rotation = matrix[:3, :3]
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not np.isclose(
            np.linalg.det(rotation), 1.0, atol=1e-6
        ):
            raise ValueError("grasp_frame_to_tcp rotation must be orthonormal with determinant +1")
        return value


class GraspGenXError(RuntimeError):
    """Base error for model loading and inference failures."""


class GraspGenXModule(IsolatedPythonModule, GraspGeneratorModule):
    """Grasp proposals implemented in a separately locked Python environment."""

    project_dir = "native/python/graspgenx"
    implementation = "graspgenx_runtime.runtime:GraspGenXRuntimeModule"
    config: GraspGenXConfig

    @rpc
    def propose_grasps(self, object_pointcloud: PointCloud2) -> GraspCandidateArray:
        """Return ranked TCP poses for an object point cloud in its input frame."""
        raise NotImplementedError

    @rpc
    def propose_grasps_for(
        self,
        cloud: PointCloud2,
        approach: list[float] | None = None,
        max_angle_deg: float = 30.0,
        limit: int = 3,
    ) -> dict[str, Any]:
        """Propose grasps on the cloud of a object of any shape, from a learned grasp model.

        Grasps come from many directions, so this suits mugs, tools and objects
        held from the side. Needs a GPU and takes about a second for 500
        candidates. The grasps are not checked for reach or collisions. Each
        entry of ``grasps`` is a tool pose: move there, e.g. with the Arm SDK's
        move_pose, then close the gripper.

        Args:
            cloud: The object's points, as localize's get_pointcloud gives them.
            approach: Unit vector [x, y, z] in the arm's base frame: the direction
                the gripper moves in, from the operator's hand into the object.
                [0, 0, -1] is straight down. None accepts any direction.
            max_angle_deg: Half-angle of the cone around approach, degrees.
            limit: How many grasps to return, best first.

        Returns ``grasps`` (each with position, orientation, score and angle_deg),
        ``considered`` and ``nearest_angle_deg``, the angle of the closest grasp
        made, which says how far off approach is when ``grasps`` is empty.
        """
        return self._propose_for(cloud, approach, max_angle_deg, limit)
