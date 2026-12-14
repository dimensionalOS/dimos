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

"""Where a robot's own links appear in a picture: the pixels the RGB-only lift cannot judge.

Pixels covered by an arm cannot tell whether an object is behind them, so the RGB-only lift
(``rgb.detect_views``) takes them as *blind*, and an outline that is mostly arm is the
robot, not an object. :meth:`LinkHulls.mask` draws the links at given poses into one
camera; :meth:`LinkHulls.tf_mask` poses them from tf.

The links are posed by tf: a manipulator's ManipulationModule publishes them in the world
at every joint reading (its model's ``tf_extra_links``, fingers at their measured opening
through ``tf_measured_joints``), so ``LinkHulls.tf_mask`` draws the robot as it stood when a
picture was taken.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from pathlib import Path
from typing import TYPE_CHECKING
import xml.etree.ElementTree as ET

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel
from scipy.spatial.transform import Rotation

from dimos.perception.camera_view import CameraView
from dimos.robot.assets.model import RobotModel

if TYPE_CHECKING:
    from dimos.protocol.tf.tf import TFLookup

FloatArray = NDArray[np.float64]


def link_poses(
    tf: TFLookup, links: Iterable[str], world_frame: str, ts: float, tolerance: float
) -> dict[str, FloatArray]:
    """Each link's world pose (4x4) in tf at ``ts``, within ``tolerance`` s.

    Links tf has no pose of then are left out.
    """
    poses = {}
    for link in links:
        transform = tf.get(world_frame, link, ts, tolerance)
        if transform is not None:
            poses[link] = transform.to_matrix()
    return poses


class LinkHulls:
    """A robot's links, each as the convex hull of its visual meshes, drawn into camera masks.

    Args:
        hulls: Each link's hull vertices in the link's own frame.
        pad_px: Dilation of the drawn mask, for pose and mesh errors.
    """

    def __init__(self, hulls: Mapping[str, FloatArray], pad_px: int = 3) -> None:
        self.hulls = {link: np.asarray(v, dtype=np.float64) for link, v in hulls.items()}
        self.pad_px = pad_px

    @classmethod
    def from_urdf(
        cls,
        urdf: str | Path,
        *,
        package_paths: Mapping[str, Path] | None = None,
        prefixes: Sequence[str] = ("",),
        pad_px: int = 3,
    ) -> LinkHulls:
        """Every link of a URDF (or Xacro) with a visual mesh, once per prefix, named
        ``prefix + link``.

        Several prefixes draw several copies of one robot, such as ``("left_", "right_")``
        for two arms. Mesh paths resolve as ``RobotModel`` resolves them: relative to the
        file or a package root, or ``package://`` URIs through ``package_paths``.
        """
        # trimesh loads on first use: the localize module imports this one.
        import trimesh

        model = RobotModel.from_file(urdf, package_paths=package_paths).load()
        hulls: dict[str, list[FloatArray]] = {}
        for link in ET.fromstring(model.xml).findall("link"):
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                if mesh is None:
                    continue
                filename = mesh.get("filename", "")
                loaded = trimesh.load(filename, force="mesh")
                if not isinstance(loaded, trimesh.Trimesh):
                    raise ValueError(f"{filename} of {link.get('name')} is not a mesh")
                vertices = np.asarray(loaded.convex_hull.vertices, dtype=np.float64)
                vertices = vertices * _floats(mesh.get("scale"), 1.0)
                origin = visual.find("origin")
                if origin is not None:
                    rotation = Rotation.from_euler("xyz", _floats(origin.get("rpy"), 0.0))
                    vertices = rotation.apply(vertices) + _floats(origin.get("xyz"), 0.0)
                hulls.setdefault(str(link.get("name")), []).append(vertices)
        return cls(
            {
                prefix + link: np.vstack(parts)
                for prefix in prefixes
                for link, parts in hulls.items()
            },
            pad_px,
        )

    def mask(self, camera: CameraView, link_poses: Mapping[str, FloatArray]) -> NDArray[np.bool_]:
        """The pixels of ``camera`` that the links cover at ``link_poses`` (4x4, world).

        Links without a pose are left out.
        """
        import cv2

        image = np.zeros((camera.height, camera.width), np.uint8)
        for link, vertices in self.hulls.items():
            pose = link_poses.get(link)
            if pose is None:
                continue
            points = vertices @ pose[:3, :3].T + pose[:3, 3]
            uv, depth = camera.project(points)
            front = depth > 0.01
            if front.sum() < 3:
                continue
            hull = cv2.convexHull(np.round(uv[front] * 4).astype(np.int32))
            cv2.fillConvexPoly(image, hull, 1, lineType=cv2.LINE_8, shift=2)
        if self.pad_px:
            size = 2 * self.pad_px + 1
            image = np.asarray(cv2.dilate(image, np.ones((size, size), np.uint8)), dtype=np.uint8)
        return image.astype(bool)

    def tf_mask(
        self,
        camera: CameraView,
        tf: TFLookup,
        ts: float,
        *,
        world_frame: str,
        tolerance: float,
    ) -> NDArray[np.bool_]:
        """The pixels of ``camera`` that the links cover as tf poses them at ``ts``.

        Links tf has no pose of within ``tolerance`` s are left out.
        """
        return self.mask(camera, link_poses(tf, self.hulls, world_frame, ts, tolerance))


class SelfMaskConfig(BaseModel):
    """The robot's own links, blind to the RGB-only lift: every link of ``urdf`` with a
    visual mesh, once per prefix (``("left_", "right_")`` for two arms), posed by tf.

    Attributes:
        urdf: The robot's URDF or Xacro.
        package_paths: Roots of the packages its ``package://`` mesh URIs name.
        prefixes: The tf names of the links are ``prefix + link``.
        pad_px: Dilation of the drawn mask, for pose and mesh errors.
    """

    urdf: Path
    package_paths: dict[str, Path] = {}
    prefixes: list[str] = [""]
    pad_px: int = 3

    def hulls(self) -> LinkHulls:
        return LinkHulls.from_urdf(
            self.urdf,
            package_paths=self.package_paths,
            prefixes=self.prefixes,
            pad_px=self.pad_px,
        )


def _floats(text: str | None, default: float) -> FloatArray:
    """A URDF vector attribute (``"x y z"``), or ``default`` in each place when absent."""
    if not text:
        return np.full(3, default)
    return np.array([float(value) for value in text.split()], dtype=np.float64)
