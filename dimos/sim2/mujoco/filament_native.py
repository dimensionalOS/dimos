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

"""Native Filament worker: GPU resources and Cocoa calls stay on its main thread."""

import math
import mmap
from multiprocessing.connection import Connection
import os
from pathlib import Path
import sys
from typing import Any

import mujoco
from mujoco import mjrf
from mujoco.studio import window as _window  # noqa: F401 -- registers Filament material resources
import numpy as np
from numpy.typing import NDArray

from dimos.sim2.camera_config import CameraConfig
from dimos.sim2.mujoco.filament import _NO_COLOR, _NO_DEPTH, RenderState, _shared_views
from dimos.sim2.mujoco.sensor_mount import SensorMount
from dimos.sim2.mujoco.view import MujocoView
from dimos.sim2.sim import WorldMirror


def normalize_legacy_lights(model: mujoco.MjModel) -> float:
    """Convert imported HDR RGB strengths to Filament's fallback color range.

    USD's classic adapter bakes radiance/exposure into RGB. Filament multiplies
    those colors by its fallback light intensity (80000 by default), so leaving
    values like 64 in RGB washes out the image. One shared scale preserves the
    relative strengths and hues. Authored photometric intensities are unchanged.
    """
    if model.nlight == 0 or np.any(model.light_intensity > 0):
        return 1.0
    scale = 1.0 / max(1.0, float(np.max(model.light_diffuse)))
    for light in (model.light_diffuse, model.light_specular, model.light_ambient):
        light *= scale
    return scale


def calibrated_camera(camera: mujoco.MjvGLCamera) -> Any:
    """Preserve asymmetric intrinsics omitted by MuJoCo 4's View convenience conversion."""
    return mjrf.Camera(
        pos=camera.pos,
        forward=camera.forward,
        up=camera.up,
        frustum_bottom=camera.frustum_bottom,
        frustum_top=camera.frustum_top,
        frustum_near=camera.frustum_near,
        frustum_far=camera.frustum_far,
        frustum_width=camera.frustum_width,
        frustum_center=camera.frustum_center,
        orthographic=camera.orthographic,
    )


class _NativeMujocoRenderer:
    """Retain scene resources, draw camera viewports together and read back once.

    MuJoCo 4.0 currently accepts one pixel read per batch on this platform. Packing
    viewports into one atlas per channel keeps the batch within that contract.
    The public adapter copies shared pixels before returning a publication.
    """

    def __init__(self) -> None:
        self._cameras: dict[str, CameraConfig] = {}
        self._camera_ids: dict[str, int] = {}
        self._context: Any = None
        self._scene: Any = None
        self._targets: dict[str, Any] = {}
        self._reads: dict[str, Any] = {}
        self._resources: Any = None
        self._lights: Any = None
        self._renderables: Any = None
        self._rects: dict[str, tuple[int, int, int, int]] = {}
        self._atlases: dict[str, Any] = {}

    def _load_geometry(
        self, scene: Path, cameras: tuple[CameraConfig, ...], robots: tuple[str, ...]
    ) -> None:
        if self._cameras:
            raise RuntimeError("close the existing camera scene before loading another")
        if not cameras or len({c.frame_id for c in cameras}) != len(cameras):
            raise ValueError("cameras require distinct, nonempty frame IDs")
        mounts = tuple(
            SensorMount(
                "camera",
                c.frame_id,
                c.frame_id,
                intrinsics=(c.fx, c.fy, c.cx, c.cy),
                resolution=(c.width, c.height),
            )
            for c in cameras
        )
        # Current sim2 owns scene compilation and world-to-joint/root mapping.
        # Filament handles HDR/postprocessing itself, without the classic RGB8 tone passes.
        self.geometry = MujocoView(scene, robots, mounts=mounts, tone_mapping=False)
        self.legacy_light_scale = normalize_legacy_lights(self.geometry.model)
        self._world = WorldMirror()
        self._cameras = {c.frame_id: c for c in cameras}
        self._camera_ids = {c.frame_id: self.geometry.model.camera(c.frame_id).id for c in cameras}

    def _set_cameras(self, sample: RenderState, camera_ids: tuple[str, ...]) -> None:
        self._world.time, self._world.entities = sample.time, sample.entities
        self.geometry.update(self._world)
        mujoco.mj_comPos(self.geometry.model, self.geometry.data)
        mujoco.mj_camlight(self.geometry.model, self.geometry.data)

    def load(
        self, scene: Path, cameras: tuple[CameraConfig, ...], robots: tuple[str, ...] = ()
    ) -> None:
        self._load_geometry(scene, cameras, robots)
        try:
            self._context = mjrf.Context(mjrf.ContextConfig())
            self._context.set_clear_color([0.0, 0.0, 0.0])
            native_scene = self._scene = self._context.create_scene(mjrf.SceneParams())
            native_scene.configure_from_model(self.geometry.model)
            # Depth edges must contain a single surface, never averaged distances.
            native_scene.set_msaa(1)
            self._resources = mjrf.ModelResources(self._context, self.geometry.model)
            self._lights = mjrf.ModelLights(native_scene, self._resources)
            self._renderables = mjrf.ModelRenderables(native_scene, self._resources)
            self._renderables.set_options(mujoco.MjvOption())
            columns = math.ceil(math.sqrt(len(cameras)))
            width = height = 0
            for start in range(0, len(cameras), columns):
                row = cameras[start : start + columns]
                x = 0
                for c in row:
                    self._rects[c.frame_id] = (x, height, c.width, c.height)
                    x += c.width
                width = max(width, x)
                height += max(c.height for c in row)
            # MuJoCo 4 recreates its offscreen swapchain when the submitted
            # viewport extents change. Share one atlas size across RGB and depth.
            for kind, dtype, pixel_format in (
                ("color", np.uint8, mjrf.PixelFormat.PIXEL_FORMAT_RGB8),
                ("depth", np.float32, mjrf.PixelFormat.PIXEL_FORMAT_R32F),
            ):
                if not any(getattr(c, kind) for c in cameras):
                    continue
                shape = (height, width, 3) if kind == "color" else (height, width)
                atlas = self._atlases[kind] = np.zeros(shape, dtype=dtype)
                config = mjrf.RenderTargetConfig(
                    width=width, height=height, color_format=pixel_format
                )
                target = self._targets[kind] = self._context.create_render_target(config)
                read = self._reads[kind] = mjrf.ReadRequest(target=target)
                read.set_buffer(atlas)
        except Exception:
            self.close()
            raise

    def render(
        self, sample: RenderState, camera_ids: tuple[str, ...]
    ) -> dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]]:
        if len(set(camera_ids)) != len(camera_ids) or not set(camera_ids) <= self._cameras.keys():
            raise ValueError("render requests require distinct configured camera IDs")
        if not camera_ids:
            return {}
        self._set_cameras(sample, camera_ids)
        model, data = self.geometry.model, self.geometry.data
        self._lights.update(data)
        self._renderables.update(data)
        result = {name: (_NO_COLOR, _NO_DEPTH) for name in camera_ids}
        for kind, atlas in self._atlases.items():
            rects = {
                name: self._rects[name] for name in camera_ids if getattr(self._cameras[name], kind)
            }
            if not rects:
                continue
            # Anchor each due subset at the atlas's upper-right corner. In
            # OpenGL coordinates this keeps the maximum viewport X/Y constant,
            # even when cameras with different rates or image types are absent.
            dx = atlas.shape[1] - max(x + w for x, y, w, h in rects.values())
            dy = -min(y for x, y, w, h in rects.values())
            rects = {name: (x + dx, y + dy, w, h) for name, (x, y, w, h) in rects.items()}
            views = []
            cameras = {}
            for name, (x, y, w, h) in rects.items():
                camera = mujoco.MjvCamera()
                camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
                camera.fixedcamid = self._camera_ids[name]
                cameras[name] = gl_camera = mujoco.mjv_camera2GLCamera(model, data, camera)
                request = mjrf.RenderRequest()
                request.scene = self._scene
                request.target = self._targets[kind]
                request.viewport.left = x
                request.viewport.bottom = atlas.shape[0] - y - h
                request.viewport.width = w
                request.viewport.height = h
                request.camera = calibrated_camera(gl_camera)
                request.post_processing = kind == "color"
                request.shadows = request.reflections = request.skybox = request.haze = False
                request.headlight = kind == "color" and bool(model.vis.headlight.active)
                request.headlight_intensity = 40000
                if kind == "depth":
                    request.draw_mode = mjrf.DrawMode.DRAW_MODE_DEPTH
                views.append(request)
            # The MuJoCo 4.0 OpenGL backend permits one readback per submission.
            # Batch all views of a channel into one atlas; share geometry across both.
            frame = self._context.render(views, [self._reads[kind]])
            self._context.wait_for_frame(frame)
            for name, gl_camera in cameras.items():
                x, y, w, h = rects[name]
                pixels = atlas[y : y + h, x : x + w]
                rgb, depth = result[name]
                if kind == "color":
                    rgb = pixels
                else:
                    # Filament's depth shader writes reversed projected Z (near=1,
                    # far=0) into R32F. Invert the projection into optical-axis metres.
                    # Postprocessing/MSAA are disabled so values remain geometric.
                    near, far = gl_camera.frustum_near, gl_camera.frustum_far
                    depth = np.where(
                        pixels > 0, near * far / (near + (far - near) * pixels), 0
                    ).astype(np.float32)
                result[name] = rgb, depth
        return result

    def close(self) -> None:
        self._reads.clear()
        self._targets.clear()
        self._renderables = self._lights = self._resources = self._scene = None
        self._context = None
        self._rects.clear()
        self._atlases.clear()
        self._cameras.clear()
        if hasattr(self, "geometry"):
            self.geometry.close()


def _serve(connection_fd: int, pixels_fd: int) -> None:
    connection = Connection(connection_fd)
    renderer = _NativeMujocoRenderer()
    memory = None
    images: dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]] = {}
    try:
        scene, cameras, robots = connection.recv()
        renderer.load(scene, cameras, robots)
        memory = mmap.mmap(pixels_fd, os.fstat(pixels_fd).st_size)
        os.close(pixels_fd)
        images = _shared_views(memory, cameras)
        connection.send((True, {"legacy_light_scale": renderer.legacy_light_scale}))
        while True:
            sample, names = connection.recv()
            result = renderer.render(sample, names)
            for name in names:
                images[name][0][:] = result[name][0]
                images[name][1][:] = result[name][1]
            connection.send((True, None))
    except EOFError:
        pass
    except Exception as error:
        connection.send((False, repr(error)))
    finally:
        renderer.close()
        images.clear()
        if memory is not None:
            memory.close()
        connection.close()


if __name__ == "__main__":
    _serve(int(sys.argv[1]), int(sys.argv[2]))
