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

"""Standalone MuJoCo 4 Filament RGB-D and geometry-ID renderer for USD scene authoring and inspection."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import mmap
from multiprocessing.connection import Connection
import os
import socket
import subprocess
import sys
import tempfile
import threading
from typing import Any

import mujoco
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.real2sim.scenes.usd_scene import build_scene
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

_PIXEL_M = 1e-5
_UNLIT_AMBIENT = (0.45, 0.45, 0.45)
_UNLIT_DIFFUSE = (0.7, 0.7, 0.7)

BodyPose = tuple[tuple[float, float, float], tuple[float, float, float, float]]


@dataclass(frozen=True)
class PinholeCamera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


def normalize_legacy_lights(model: mujoco.MjModel) -> float:
    """Scale imported HDR RGB light colors when photometric intensities are unset."""
    if model.nlight == 0 or np.any(model.light_intensity > 0):
        return 1.0
    scale = 1.0 / max(1.0, float(np.max(model.light_diffuse)))
    for light in (model.light_diffuse, model.light_specular, model.light_ambient):
        light *= scale
    return scale


def select_surfaces(model: mujoco.MjModel) -> None:
    """Show authored visual geometry and hide collision envelopes on bodies that have both."""
    visual_bodies = {
        int(model.geom_bodyid[i])
        for i in range(model.ngeom)
        if model.geom_contype[i] == model.geom_conaffinity[i] == 0
    }
    for i in range(model.ngeom):
        body = int(model.geom_bodyid[i])
        hidden = model.geom_group[i] >= 3 or (
            body != 0
            and body in visual_bodies
            and (model.geom_contype[i] or model.geom_conaffinity[i])
        )
        model.geom_group[i] = 3 if hidden else 0


def _shared_buffers(
    memory: mmap.mmap, camera: PinholeCamera
) -> tuple[NDArray[np.uint8], NDArray[np.float32]]:
    color_bytes = camera.width * camera.height * 3
    color: NDArray[np.uint8] = np.ndarray((camera.height, camera.width, 3), np.uint8, memory, 0)
    depth_offset = (color_bytes + 3) // 4 * 4
    depth: NDArray[np.float32] = np.ndarray(
        (camera.height, camera.width), np.float32, memory, depth_offset
    )
    return color, depth


def _load_lights(spec: mujoco.MjSpec, scene: UsdModel) -> tuple[dict[str, float], bool]:
    """Import USD UsdLux lights omitted by MuJoCo 4.0's native USD decoder."""
    pxr = load_pxr()
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "camera lights", root))
    names = {path.lstrip("/"): frame for frame, path in world_frame_prims(stage).items()}
    exposures: dict[str, float] = {}
    shadows = False
    transforms = UsdGeom.XformCache()
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdLux.LightAPI):
            continue
        dome = prim.IsA(UsdLux.DomeLight) or prim.GetTypeName() == "DomeLight_1"
        panel = prim.IsA(UsdLux.RectLight) or prim.IsA(UsdLux.DiskLight)
        if not (dome or panel or prim.IsA(UsdLux.DistantLight) or prim.IsA(UsdLux.SphereLight)):
            raise ValueError(
                f"MuJoCo camera cannot render USD light {prim.GetPath()}: {prim.GetTypeName()}"
            )
        if UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        light = UsdLux.LightAPI(prim)
        transform = transforms.GetLocalToWorldTransform(prim)
        parent = prim.GetParent()
        while parent and not parent.HasAPI(UsdPhysics.RigidBodyAPI):
            parent = parent.GetParent()
        body = spec.worldbody
        if parent:
            path = str(parent.GetPath()).lstrip("/")
            name = names.get(path, path)
            body = spec.body(name)
            transform = transform * transforms.GetLocalToWorldTransform(parent).GetInverse()
        color = np.asarray(light.GetColorAttr().Get(), dtype=float)
        if light.GetEnableColorTemperatureAttr().Get():
            color *= UsdLux.BlackbodyTemperatureAsRgb(light.GetColorTemperatureAttr().Get())
        strength = float(light.GetIntensityAttr().Get())
        stops = float(light.GetExposureAttr().Get())
        if dome:
            spec.worldbody.add_light(
                name=str(prim.GetPath()),
                type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                dir=(0.0, 0.0, -1.0),
                diffuse=np.zeros(3),
                specular=np.zeros(3),
                ambient=color * strength * 2**stops * float(light.GetDiffuseAttr().Get()),
                castshadow=False,
            )
            continue
        # Zero stops is unit exposure. Leaving intensity at zero disables this
        # light as soon as any other light enables MuJoCo's photometric mode.
        exposures[str(prim.GetPath())] = stops
        directional = prim.IsA(UsdLux.DistantLight)
        shaping = UsdLux.ShapingAPI(prim)
        cone = shaping.GetShapingConeAngleAttr().Get() if shaping else None
        if panel:
            cone = 90.0 if cone is None else min(90.0, float(cone))
            if not light.GetNormalizeAttr().Get():
                if prim.IsA(UsdLux.RectLight):
                    rect = UsdLux.RectLight(prim)
                    area = float(rect.GetWidthAttr().Get()) * float(rect.GetHeightAttr().Get())
                else:
                    area = math.pi * float(UsdLux.DiskLight(prim).GetRadiusAttr().Get()) ** 2
                x = transform.TransformDir(Gf.Vec3d(1, 0, 0))
                y = transform.TransformDir(Gf.Vec3d(0, 1, 0))
                strength *= area * Gf.Cross(x, y).GetLength()
        shadow = UsdLux.ShadowAPI(prim)
        casts_shadow = shadow.GetShadowEnableAttr().Get() if shadow else True
        shadows |= bool(casts_shadow)
        kind = (
            mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
            if directional
            else mujoco.mjtLightType.mjLIGHT_SPOT
            if cone is not None
            else mujoco.mjtLightType.mjLIGHT_POINT  # type: ignore[attr-defined]
        )
        body.add_light(
            name=str(prim.GetPath()),
            type=kind,
            pos=tuple(transform.ExtractTranslation()),
            dir=tuple(transform.TransformDir(Gf.Vec3d(0, 0, -1))),
            diffuse=color * strength * float(light.GetDiffuseAttr().Get()),
            specular=color * strength * float(light.GetSpecularAttr().Get()),
            cutoff=float(cone) if cone is not None else 90,
            attenuation=(1, 0, 1) if not directional else (1, 0, 0),
            castshadow=bool(casts_shadow),
        )
    return exposures, shadows


class FilamentCameraRenderer:
    """Offscreen MuJoCo 4 Filament RGB-D and geom-ID renderer in an isolated worker process.

    Running Filament on a dedicated main thread satisfies Cocoa swapchain constraints on macOS
    and cleanly releases GPU resources across repeated relighting passes without any runtime
    dependency on Sim2 or WorldState.
    """

    def __init__(self, *, frame_timeout: float | None = None) -> None:
        self._frame_timeout = frame_timeout
        self._process: subprocess.Popen[bytes] | None = None
        self._connection: Connection | None = None
        self._memory: mmap.mmap | None = None
        self._color: NDArray[np.uint8] | None = None
        self._depth: NDArray[np.float32] | None = None
        self._cancelled = threading.Event()
        self.paths: tuple[str, ...] = ()

    def _receive(self, timeout: float | None) -> Any:
        if self._connection is None or not self._connection.poll(timeout):
            self.cancel()
            raise TimeoutError("Filament renderer did not answer within its deadline")
        ok, result = self._connection.recv()
        if not ok:
            raise RuntimeError(f"Filament renderer: {result}")
        return result

    def load(self, scene: UsdModel, camera: PinholeCamera) -> None:
        if self._process is not None:
            raise RuntimeError("Close the existing camera scene before loading another")
        self._cancelled.clear()
        parent, child = socket.socketpair()
        self._connection = Connection(parent.detach())
        size = (camera.width * camera.height * 3 + 3) // 4 * 4 + camera.width * camera.height * 4
        try:
            with tempfile.TemporaryFile() as pixels:
                pixels.truncate(size)
                self._memory = mmap.mmap(pixels.fileno(), size)
                self._color, self._depth = _shared_buffers(self._memory, camera)
                self._process = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        "dimos.real2sim.scenes.filament_camera",
                        str(child.fileno()),
                        str(pixels.fileno()),
                    ],
                    pass_fds=(child.fileno(), pixels.fileno()),
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                )
            child.close()
            self._connection.send((replace(scene), camera))
            self.paths = self._receive(60.0)
        except BaseException:
            child.close()
            self.close()
            raise

    def render(
        self,
        center: tuple[float, float, float],
        camera_from_world: tuple[tuple[float, float, float], ...],
        *,
        body_poses: dict[str, BodyPose] | None = None,
    ) -> tuple[NDArray[np.uint8], NDArray[np.float32]]:
        self._request(center, camera_from_world, body_poses=body_poses, segmentation=False)
        assert self._color is not None and self._depth is not None
        return self._color.copy(), self._depth.copy()

    def geom_ids(
        self,
        center: tuple[float, float, float],
        camera_from_world: tuple[tuple[float, float, float], ...],
        *,
        body_poses: dict[str, BodyPose] | None = None,
    ) -> NDArray[np.int32]:
        """Render optical ownership IDs: 0 for background, otherwise geom index + 1."""
        self._request(center, camera_from_world, body_poses=body_poses, segmentation=True)
        assert self._color is not None
        red, green, blue = np.moveaxis(self._color.astype(np.int32), 2, 0)
        return np.asarray(red | (green << 8) | (blue << 16), dtype=np.int32)

    def _request(
        self,
        center: tuple[float, float, float],
        camera_from_world: tuple[tuple[float, float, float], ...],
        *,
        body_poses: dict[str, BodyPose] | None,
        segmentation: bool,
    ) -> None:
        if self._cancelled.is_set() or self._connection is None:
            raise RuntimeError("Filament renderer is closed")
        self._connection.send((center, camera_from_world, body_poses, segmentation))
        self._receive(self._frame_timeout)

    def cancel(self) -> None:
        self._cancelled.set()
        if self._process is not None and self._process.poll() is None:
            self._process.terminate()

    def close(self) -> None:
        if self._connection is not None:
            self._connection.close()
            self._connection = None
        if self._process is not None:
            try:
                self._process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait(timeout=1.0)
            self._process = None
        self._color = None
        self._depth = None
        if self._memory is not None:
            self._memory.close()
            self._memory = None


class _NativeWorker:
    def __init__(self) -> None:
        self.model: mujoco.MjModel | None = None
        self.data: mujoco.MjData | None = None
        self._cam_id = 0
        self._shadows = False
        self._context: Any = None
        self._scene: Any = None
        self._resources: Any = None
        self._lights: Any = None
        self._renderables: Any = None
        self._targets: dict[str, Any] = {}
        self._reads: dict[str, Any] = {}
        self._atlases: dict[str, Any] = {}
        self._camera: PinholeCamera | None = None

    def load(self, scene: UsdModel, camera: PinholeCamera) -> tuple[str, ...]:
        from mujoco import mjrf
        from mujoco.studio import (
            window as _window,  # noqa: F401 -- registers Filament material resources
        )

        spec = build_scene(scene, kinematic=True)
        exposures, self._shadows = _load_lights(spec, scene)
        if not spec.lights:
            spec.visual.headlight.ambient = _UNLIT_AMBIENT
            spec.visual.headlight.diffuse = _UNLIT_DIFFUSE
        spec.worldbody.add_camera(
            name="real2sim_view",
            resolution=[camera.width, camera.height],
            sensor_size=[camera.width * _PIXEL_M, camera.height * _PIXEL_M],
            focal_pixel=[camera.fx, camera.fy],
            principal_pixel=[camera.width / 2 - camera.cx, camera.height / 2 - camera.cy],
        )
        model = self.model = spec.compile()
        data = self.data = mujoco.MjData(model)
        select_surfaces(model)
        normalize_legacy_lights(model)
        for light_name, stops in exposures.items():
            model.light_intensity[model.light(light_name).id] = 80000.0 * 2.0**stops
        model.vis.map.znear = 0.01 / model.stat.extent
        self._cam_id = model.camera("real2sim_view").id
        self._camera = camera
        mujoco.mj_forward(model, data)

        self._context = mjrf.Context(mjrf.ContextConfig())
        self._context.set_clear_color([0.0, 0.0, 0.0])
        native_scene = self._scene = self._context.create_scene(mjrf.SceneParams())
        native_scene.configure_from_model(model)
        native_scene.set_msaa(1)
        self._resources = mjrf.ModelResources(self._context, model)
        self._lights = mjrf.ModelLights(native_scene, self._resources)
        self._renderables = mjrf.ModelRenderables(native_scene, self._resources)
        self._renderables.set_options(mujoco.MjvOption())

        for kind, dtype, pixel_format in (
            ("color", np.uint8, mjrf.PixelFormat.PIXEL_FORMAT_RGB8),
            ("depth", np.float32, mjrf.PixelFormat.PIXEL_FORMAT_R32F),
        ):
            shape: tuple[int, ...] = (
                (camera.height, camera.width, 3)
                if kind == "color"
                else (camera.height, camera.width)
            )
            atlas = self._atlases[kind] = np.zeros(shape, dtype=dtype)
            config = mjrf.RenderTargetConfig(
                width=camera.width, height=camera.height, color_format=pixel_format
            )
            target = self._targets[kind] = self._context.create_render_target(config)
            read = self._reads[kind] = mjrf.ReadRequest(target=target)
            read.set_buffer(atlas)
        return ("", *(model.geom(i).name for i in range(model.ngeom)))

    def render(
        self,
        center: tuple[float, float, float],
        camera_from_world: tuple[tuple[float, float, float], ...],
        body_poses: dict[str, BodyPose] | None,
        *,
        segmentation: bool,
    ) -> tuple[NDArray[np.uint8], NDArray[np.float32]]:
        from mujoco import mjrf

        assert self.model is not None and self.data is not None and self._camera is not None
        model, data = self.model, self.data
        if body_poses:
            for name, (pos, quat_wxyz) in body_poses.items():
                mocap = int(model.body(name).mocapid[0])
                data.mocap_pos[mocap] = pos
                data.mocap_quat[mocap] = quat_wxyz
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
        axes = np.asarray(camera_from_world, dtype=float).T
        model.cam_pos[self._cam_id] = center
        model.cam_quat[self._cam_id] = Rotation.from_matrix(axes @ np.diag([1, -1, -1])).as_quat(
            scalar_first=True
        )
        mujoco.mj_camlight(model, data)
        self._lights.update(data)
        self._renderables.update(data)

        mj_cam = mujoco.MjvCamera()
        mj_cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        mj_cam.fixedcamid = self._cam_id
        gl_cam = mujoco.mjv_camera2GLCamera(model, data, mj_cam)
        rf_cam = mjrf.Camera(
            pos=gl_cam.pos,
            forward=gl_cam.forward,
            up=gl_cam.up,
            frustum_bottom=gl_cam.frustum_bottom,
            frustum_top=gl_cam.frustum_top,
            frustum_near=gl_cam.frustum_near,
            frustum_far=gl_cam.frustum_far,
            frustum_width=gl_cam.frustum_width,
            frustum_center=gl_cam.frustum_center,
            orthographic=gl_cam.orthographic,
        )

        rgb = self._atlases["color"]
        depth = self._atlases["depth"]
        for kind in ("color",) if segmentation else ("color", "depth"):
            request = mjrf.RenderRequest()
            request.scene = self._scene
            request.target = self._targets[kind]
            request.viewport.left = 0
            request.viewport.bottom = 0
            request.viewport.width = self._camera.width
            request.viewport.height = self._camera.height
            request.camera = rf_cam
            shading = kind == "color" and not segmentation
            request.post_processing = shading
            request.shadows = shading and self._shadows
            request.reflections = request.skybox = request.haze = False
            request.headlight = shading and bool(model.vis.headlight.active)
            request.headlight_intensity = 40000
            if kind == "depth":
                request.draw_mode = mjrf.DrawMode.DRAW_MODE_DEPTH
            elif segmentation:
                request.draw_mode = mjrf.DrawMode.DRAW_MODE_SEGMENTATION_BY_ID
            frame = self._context.render([request], [self._reads[kind]])
            self._context.wait_for_frame(frame)
            if kind == "depth":
                near, far = gl_cam.frustum_near, gl_cam.frustum_far
                pixels = self._atlases["depth"]
                depth = np.where(pixels > 0, near * far / (near + (far - near) * pixels), 0).astype(
                    np.float32
                )
        return rgb, depth

    def close(self) -> None:
        self._reads.clear()
        self._targets.clear()
        self._renderables = self._lights = self._resources = self._scene = None
        self._context = None
        self._atlases.clear()


def _serve(connection_fd: int, pixels_fd: int) -> None:
    connection = Connection(connection_fd)
    worker = _NativeWorker()
    memory = None
    try:
        scene, camera = connection.recv()
        paths = worker.load(scene, camera)
        memory = mmap.mmap(pixels_fd, os.fstat(pixels_fd).st_size)
        os.close(pixels_fd)
        color_buf, depth_buf = _shared_buffers(memory, camera)
        connection.send((True, paths))
        while True:
            center, camera_from_world, body_poses, segmentation = connection.recv()
            rgb, depth = worker.render(
                center, camera_from_world, body_poses, segmentation=segmentation
            )
            color_buf[:] = rgb
            if not segmentation:
                depth_buf[:] = depth
            connection.send((True, None))
    except EOFError:
        pass
    except Exception as error:
        connection.send((False, repr(error)))
    finally:
        worker.close()
        if memory is not None:
            memory.close()
        connection.close()


if __name__ == "__main__":
    _serve(int(sys.argv[1]), int(sys.argv[2]))
