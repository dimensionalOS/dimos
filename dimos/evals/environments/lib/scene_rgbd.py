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


"""Calibrated RGB-D exposures from an existing stepped plant, including scene occlusion."""

from contextlib import ExitStack

import cv2
import mujoco
import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict

from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.sim2.sensors.camera.renderers.mujoco import normalize_legacy_lights
from dimos.simulation.scenes.kitchen_living.optics import DEFAULT_MOUNT, DEFAULT_VIEW, OpticalNoise


class CameraInstallation(BaseModel):
    """Physical placement in the plant, independent of the localizer's fitted transform."""

    model_config = ConfigDict(frozen=True, extra="forbid")
    intrinsics: CameraIntrinsics = DEFAULT_VIEW
    mount: Registration = DEFAULT_MOUNT


class SceneRGBD:
    """Render color and axial range from one exposure without stepping the simulator.

    Tags are ordinary visuals on the links in USD. The imager has no object
    list, segmentation buffer or direct access to contacts. All camera noise
    is applied before the first image consumer, including registration.
    """

    def __init__(
        self,
        resources: ExitStack,
        model: mujoco.MjModel,
        noise: OpticalNoise,
        view: CameraIntrinsics = DEFAULT_VIEW,
        mount: Registration = DEFAULT_MOUNT,
    ) -> None:
        self.noise = noise
        self.view = view
        self.info = view.info(mount.optical_frame)
        self.transform = mount.transform().to_matrix()
        self.bias_m = noise.depth_bias_m + mount.depth_bias_m
        self.rng = np.random.default_rng(noise.seed)
        normalize_legacy_lights(model)
        model.vis.global_.offwidth, model.vis.global_.offheight = view.width, view.height
        model.vis.headlight.active = 1
        model.vis.headlight.diffuse[:] = 0.58
        model.vis.headlight.ambient[:] = 0.58
        self.renderer = resources.enter_context(
            mujoco.Renderer(model, height=view.height, width=view.width)
        )
        self.remap: tuple[NDArray[np.float32], NDArray[np.float32]] | None = None
        if view.fx != view.fy or any(view.distortion):
            # The classic viewer assumes square pixels. Reproject a wider
            # raster without interpolating depth across object boundaries.
            y, x = np.indices((view.height, view.width), dtype=np.float32)
            f = min(view.fx, view.fy)
            normalized = cv2.undistortPoints(
                np.stack((x, y), axis=-1).reshape(-1, 1, 2),
                np.array(self.info.K).reshape(3, 3),
                np.array(view.distortion),
            ).reshape(view.height, view.width, 2)
            self.remap = (view.cx + normalized[:, :, 0] * f, view.cy + normalized[:, :, 1] * f)

    def capture(self, data: mujoco.MjData, ts: float) -> tuple[Image, Image]:
        view = self.view
        start = self.noise.blackout_start_s
        if start is not None and start <= data.time < start + self.noise.blackout_duration_s:
            return (
                Image.from_numpy(
                    np.zeros((view.height, view.width, 3), np.uint8),
                    ImageFormat.RGB,
                    self.info.frame_id,
                    ts,
                ),
                Image.from_numpy(
                    np.zeros((view.height, view.width), np.uint16),
                    ImageFormat.DEPTH16,
                    self.info.frame_id,
                    ts,
                ),
            )
        dx, dy = self.rng.normal(0, self.noise.jitter_px, 2)
        renderer = self.renderer
        renderer.disable_depth_rendering()
        renderer.update_scene(data)
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        # MuJoCo exposes both GL eyes in Python but omits them from the 4.0 stub.
        for eye in renderer.scene.camera:  # type: ignore[attr-defined]
            eye.pos[:] = self.transform[:3, 3]
            eye.forward[:] = self.transform[:3, 2]
            eye.up[:] = -self.transform[:3, 1]
            pixel = eye.frustum_near / min(view.fx, view.fy)
            eye.frustum_top = (view.cy + 0.5 + dy) * pixel
            eye.frustum_bottom = eye.frustum_top - view.height * pixel
            eye.frustum_center = ((view.width - 1) / 2 - view.cx - dx) * pixel
            eye.frustum_width = view.width * pixel / 2
        rgb = renderer.render()
        renderer.enable_depth_rendering()
        depth = renderer.render()
        if self.remap is not None:
            rgb = cv2.remap(rgb, *self.remap, cv2.INTER_LINEAR)
            depth = cv2.remap(depth, *self.remap, cv2.INTER_NEAREST)
        valid = np.isfinite(depth) & (depth > 0) & (depth < 10)
        depth += self.bias_m
        if self.noise.depth_sigma_m:
            depth += (
                self.rng.standard_normal(depth.shape, dtype=np.float32) * self.noise.depth_sigma_m
            )
        if self.noise.missing_fraction:
            valid &= self.rng.random(depth.shape, dtype=np.float32) >= self.noise.missing_fraction
        depth[~valid | (depth <= 0)] = 0
        return (
            Image.from_numpy(rgb, ImageFormat.RGB, self.info.frame_id, ts),
            Image.from_numpy(
                np.rint(depth * 1000).astype(np.uint16), ImageFormat.DEPTH16, self.info.frame_id, ts
            ),
        )
