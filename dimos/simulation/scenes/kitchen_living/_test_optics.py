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


"""Synthetic image generator for hermetic localizer tests without a graphics context."""

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.manipulation.surfaces import WorkSurface
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.perception.fiducial.rgbd import TagMount
from dimos.simulation.scenes.kitchen_living.optics import (
    BODY_TAG,
    DEFAULT_MOUNT,
    DEFAULT_VIEW,
    RIM_TAGS,
    TAG_SIZE_M,
    OpticalNoise,
)

LINKS = ("main/torso_link", "/apartment/tote_sand")


class OverheadCamera:
    """Pinhole projection of planar tags in the surveyed aisle.

    This reduced sensor model deliberately omits background texture, automatic
    exposure, general scene occlusion and multipath. Tags leaving the image
    or facing away are invisible. Depth is axial in millimetres. Detection,
    identity and lifting run separately from the rendered pixels.
    """

    def __init__(
        self,
        noise: OpticalNoise,
        size_m: float = TAG_SIZE_M,
        *,
        torso: TagMount = BODY_TAG,
        load: tuple[TagMount, ...] = RIM_TAGS,
        surfaces: tuple[WorkSurface, ...] = (),
        intrinsics: CameraIntrinsics = DEFAULT_VIEW,
        mount: Registration = DEFAULT_MOUNT,
    ) -> None:
        ids = {m.marker_id for m in (torso, *load)}
        if len(ids) != len(load) + 1 or max(ids) >= 50:
            raise ValueError("Provide distinct 4x4_50 dictionary markers")
        self.noise = noise
        self.rng = np.random.default_rng(noise.seed)
        self.mounts = {LINKS[0]: (torso,), LINKS[1]: load}
        self.size_m = size_m
        self.info = intrinsics.info(mount.optical_frame)
        self.transform = mount.transform()
        self.bias = mount.depth_bias_m + noise.depth_bias_m
        self._matrix = np.asarray(self.info.K, dtype=float).reshape(3, 3)
        self._inverse = np.linalg.inv(self._matrix)
        self._camera = np.linalg.inv(self.transform.to_matrix())
        self._corners = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) * size_m / 2
        self._dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self._tags: dict[int, NDArray[np.uint8]] = {}
        self._source = np.array([[0, 0], [192, 0], [192, 192], [0, 192]], dtype=np.float32) - 0.5
        self._background = self._surface_depth(surfaces)

    def _surface_depth(self, surfaces: tuple[WorkSurface, ...]) -> NDArray[np.uint16]:
        """Fixed-pattern error on static surfaces, separate from the moving tag noise."""
        depth = np.zeros((self.info.height, self.info.width), dtype=np.uint16)
        rng = np.random.default_rng([self.noise.seed, 1])
        for surface in surfaces:
            corners = np.array([[x, y, surface.height] for x in surface.x for y in surface.y])
            optical = corners @ self._camera[:3, :3].T + self._camera[:3, 3]
            if optical[:, 2].min() <= 0.1:
                raise ValueError("The camera must face both surveyed worktops")
            image = optical @ self._matrix.T
            pixels = np.rint(image[:, :2] / image[:, 2:]).astype(int)
            (x0, y0), (x1, y1) = np.clip(
                [pixels.min(axis=0), pixels.max(axis=0)], 0, [self.info.width, self.info.height]
            )
            # Intersect the actual surveyed plane with each axial ray. A
            # tilted or landscape camera has neither constant depth nor
            # axis-aligned worktop silhouettes.
            if x1 <= x0 or y1 <= y0:
                continue
            window = depth[y0:y1, x0:x1]
            row, col = np.ogrid[y0:y1, x0:x1]
            normal = self._camera[:3, 2]
            coeff = normal @ self._inverse
            z = (normal @ optical[0]) / (col * coeff[0] + row * coeff[1] + coeff[2])
            hull = cv2.convexHull((pixels - [x0, y0]).astype(np.int32))
            mask = cv2.fillConvexPoly(np.zeros(window.shape, np.uint8), hull, 1)
            measured = rng.normal(z + self.bias, self.noise.depth_sigma_m)
            visible = (mask != 0) & (measured > 0) & (measured < 65.535)
            visible &= (window == 0) | (measured * 1000 < window)
            measured[rng.random(window.shape) < self.noise.missing_fraction] = 0
            window[visible] = np.rint(1000 * measured[visible]).astype(np.uint16)
        return depth

    def render_links(
        self, ts: float, elapsed_s: float, links: dict[str, tuple[NDArray[np.float64], Rotation]]
    ) -> tuple[Image, Image]:
        targets = {}
        for name, (position, orientation) in links.items():
            for tag in self.mounts[name]:
                targets[tag.marker_id] = (position + orientation.apply(tag.offset_m), orientation)
        return self.capture(ts, elapsed_s, targets)

    def capture(
        self, ts: float, elapsed_s: float, tags: dict[int, tuple[NDArray[np.float64], Rotation]]
    ) -> tuple[Image, Image]:
        w, h = self.info.width, self.info.height
        image = np.full((h, w), 235, dtype=np.uint8)
        depth = self._background.copy()
        start = self.noise.blackout_start_s
        if start is None or not start <= elapsed_s < start + self.noise.blackout_duration_s:
            # Missing range samples do not make a nearer printed tag transparent.
            z_buffer = depth.copy()
            for key, (position, orientation) in tags.items():
                self._project(image, depth, z_buffer, key, position, orientation)
        return (
            Image.from_numpy(image, ImageFormat.GRAY, self.info.frame_id, ts),
            Image.from_numpy(depth, ImageFormat.DEPTH16, self.info.frame_id, ts),
        )

    def _project(
        self,
        image: NDArray[np.uint8],
        depth: NDArray[np.uint16],
        z_buffer: NDArray[np.uint16],
        key: int,
        position: NDArray[np.float64],
        rotation: Rotation,
    ) -> None:
        origin = self._camera[:3, :3] @ position + self._camera[:3, 3]
        axes = self._camera[:3, :3] @ rotation.as_matrix()
        normal = axes[:, 2]
        corners = self._corners @ axes.T + origin
        if normal @ origin >= 0 or np.min(corners[:, 2]) < 0.1:
            return
        homogeneous = corners @ self._matrix.T
        xy = homogeneous[:, :2] / homogeneous[:, 2:]
        xy += self.rng.normal(0, self.noise.jitter_px, 2)
        x, y = np.floor(xy.min(axis=0)).astype(int) - 4
        right, bottom = np.ceil(xy.max(axis=0)).astype(int) + 5
        if min(x, y) < 0 or right > image.shape[1] or bottom > image.shape[0]:
            return
        width, height = right - x, bottom - y
        # Supersample in the tag's bounding rectangle to limit corner aliasing.
        up = 5
        destination = ((xy - [x, y] + 0.5) * up - 0.5).astype(np.float32)
        homography = cv2.getPerspectiveTransform(self._source, destination)
        if key not in self._tags:
            self._tags[key] = np.asarray(
                cv2.aruco.generateImageMarker(self._dictionary, key, 192), dtype=np.uint8
            )
        rendered = cv2.warpPerspective(
            self._tags[key], homography, (up * width, up * height), borderValue=255
        )
        gray = cv2.resize(rendered, (width, height), interpolation=cv2.INTER_AREA)
        # Intersect pixel rays with the printed plane. Invalid depth uses
        # the same zero sentinel as the hardware driver.
        rows, cols = np.mgrid[y:bottom, x:right]
        coeff = normal @ self._inverse
        plane = (normal @ origin) / (cols * coeff[0] + rows * coeff[1] + coeff[2])
        window = z_buffer[y:bottom, x:right]
        distance = (plane + self.bias) * 1000
        visible = (window == 0) | (distance < window)
        plane += self.rng.normal(self.bias, self.noise.depth_sigma_m, plane.shape)
        plane[self.rng.random(plane.shape) < self.noise.missing_fraction] = 0
        mask = cv2.fillConvexPoly(np.zeros_like(gray), np.rint(xy - [x, y]).astype(np.int32), 1)
        image[y:bottom, x:right][visible] = cv2.GaussianBlur(gray, (3, 3), 0.58)[visible]
        painted = visible & (mask != 0)
        window[painted] = np.rint(distance[painted]).astype(np.uint16)
        depth[y:bottom, x:right][painted] = np.rint(plane[painted] * 1000).astype(np.uint16)
