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

from importlib import import_module
import math
import mmap
from multiprocessing.connection import Connection
import os
import sys
from typing import Any

import mujoco
from mujoco import mjrf
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import scene_revision
from dimos.sim2.geometry.optical import build_optical_scene
from dimos.sim2.geometry.query import MujocoGeometry
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.renderers.mujoco import (
    _NO_COLOR,
    _NO_DEPTH,
    _shared_views,
    normalize_legacy_lights,
)
from dimos.utils.usd_utils.frames import world_frame_prims
from dimos.utils.usd_utils.pxr import layer_from, load_pxr

# Registers Filament's material resources.
import_module("mujoco.studio.window")

# A hemisphere's half-angle, the cone a USD rect or disk light emits into, in degrees.
_HEMISPHERE_DEG = math.degrees(math.pi / 2)
# Headlight strength (RGB, 0 to 1) for a scene with no authored light.
_UNLIT_AMBIENT = (0.45, 0.45, 0.45)
_UNLIT_DIFFUSE = (0.7, 0.7, 0.7)


class _NativeMujocoRenderer:
    """Retain scene resources, draw camera viewports together and read back once.

    MuJoCo 4.0 currently accepts one pixel read per batch on this platform. Packing
    viewports into one atlas per channel keeps the batch within that contract.
    The public adapter copies shared pixels before returning a publication.
    """

    def __init__(self, dome_lux: float = 0.0) -> None:
        self._dome_lux = dome_lux
        self._cameras: dict[str, CameraConfig] = {}
        self._camera_ids: dict[str, int] = {}
        self._views: dict[str, tuple[str | None, NDArray[np.float64]]] = {}
        self._context: Any = None
        self._scene: Any = None
        self._targets: dict[str, Any] = {}
        self._reads: dict[str, Any] = {}
        self._resources: Any = None
        self._lights: Any = None
        self._renderables: Any = None
        self._rects: dict[str, tuple[int, int, int, int]] = {}
        self._atlases: dict[str, Any] = {}

    def _load_geometry(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        if self._cameras:
            raise RuntimeError("close the existing camera scene before loading another")
        frames = {camera.frame_id for camera in cameras}
        if not cameras or len(frames) != len(cameras) or "" in frames:
            raise ValueError("cameras require distinct, nonempty frame IDs")
        spec = build_optical_scene(scene)
        # Depth ignores lighting, so a depth-only renderer reads none of the scene's lights.
        if any(camera.color for camera in cameras):
            _load_lights(spec, scene, self._dome_lux)
        if spec.lights:
            # A USD scene is lit only by its own lights; a camera has no headlight of its own.
            spec.visual.headlight.active = 0
        else:
            # A scene with no authored light is lit by the camera's headlight alone, which MuJoCo's default leaves too dark.
            spec.visual.headlight.ambient = _UNLIT_AMBIENT
            spec.visual.headlight.diffuse = _UNLIT_DIFFUSE
        for view, camera in enumerate(cameras):
            # The full pinhole model (sensor size, both focal lengths, principal point), so CameraInfo's intrinsics are what renders; lengths are in pixels, as only their ratios set the view.
            spec.worldbody.add_camera(
                name=f"sim2_view_{view}",
                resolution=[camera.width, camera.height],
                sensor_size=[camera.width, camera.height],
                focal_pixel=[camera.fx, camera.fy],
                # MuJoCo measures the principal point from the image center, toward decreasing pixel coordinates.
                principal_pixel=[camera.width / 2 - camera.cx, camera.height / 2 - camera.cy],
            )
        self.geometry = MujocoGeometry(spec.compile(), scene_revision(scene))
        self.geometry.select_surfaces()
        normalize_legacy_lights(self.geometry.model)
        self._views = {camera.frame_id: self._camera_view(scene, camera) for camera in cameras}
        # MuJoCo scales clipping by the scene extent; keep a 1 cm near plane.
        self.geometry.model.vis.map.znear = 0.01 / self.geometry.model.stat.extent
        self._cameras = {camera.frame_id: camera for camera in cameras}
        self._camera_ids = {
            camera.frame_id: self.geometry.model.camera(f"sim2_view_{view}").id
            for view, camera in enumerate(cameras)
        }

    def _camera_view(
        self, scene: UsdModel, camera: CameraConfig
    ) -> tuple[str | None, NDArray[np.float64]]:
        """The body ``camera``'s USD Camera prim rides (None: the world) and the prim's fixed pose in it; a renderer that places its views by hand overrides this."""
        pxr = load_pxr()
        root = scene.source_path.parent if scene.source_path else None
        stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "camera prims", root))
        frames = world_frame_prims(stage)
        names = {path: frame for frame, path in frames.items()}
        path = frames.get(camera.usd_frame_id)
        prim = stage.GetPrimAtPath("/" + path) if path else None
        if not prim or not prim.IsA(pxr.UsdGeom.Camera):
            raise ValueError(
                f"camera {camera.frame_id!r} draws from {camera.usd_frame_id!r}, which is not a "
                f"USD Camera prim of the composed scene"
            )
        projection = pxr.UsdGeom.Camera(prim).GetProjectionAttr().Get()
        if projection != pxr.UsdGeom.Tokens.perspective:
            raise ValueError(
                f"camera {camera.frame_id!r} is {projection}; only pinhole cameras render"
            )
        transforms = pxr.UsdGeom.XformCache()

        def world(frame: Any) -> NDArray[np.float64]:
            # Gf is row-vector; a scaled ancestor leaves only its rotation.
            matrix = np.array(transforms.GetLocalToWorldTransform(frame), dtype=float).T
            left_singular, _, right_singular = np.linalg.svd(matrix[:3, :3])
            matrix[:3, :3] = left_singular @ right_singular
            return matrix

        carrier = prim
        while carrier and not carrier.IsPseudoRoot():
            body = names.get(str(carrier.GetPath())[1:])
            if body in self.geometry.body_ids:
                return body, np.linalg.inv(world(carrier)) @ world(prim)
            carrier = carrier.GetParent()
        return None, world(prim)

    def _set_cameras(self, sample: WorldState, camera_ids: tuple[str, ...]) -> None:
        self.geometry.set_poses(sample)
        model, data = self.geometry.model, self.geometry.data
        for name in camera_ids:
            body, offset = self._views[name]
            world = np.eye(4)
            if body is not None:
                index = model.body(body).id
                world[:3, :3] = data.xmat[index].reshape(3, 3)
                world[:3, 3] = data.xpos[index]
            view = world @ offset
            # A MuJoCo camera looks down -Z with +Y up, as a USD Camera prim does.
            camera = self._camera_ids[name]
            model.cam_pos[camera] = view[:3, 3]
            model.cam_quat[camera] = Rotation.from_matrix(view[:3, :3]).as_quat(scalar_first=True)
        mujoco.mj_camlight(self.geometry.model, self.geometry.data)

    def load(self, scene: UsdModel, cameras: tuple[CameraConfig, ...]) -> None:
        self._load_geometry(scene, cameras)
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
                left = 0
                for camera in row:
                    self._rects[camera.frame_id] = (left, height, camera.width, camera.height)
                    left += camera.width
                width = max(width, left)
                height += max(camera.height for camera in row)
            # MuJoCo 4 recreates its offscreen swapchain when the viewport extents change, so RGB and depth share one atlas size.
            for kind, dtype, pixel_format in (
                ("color", np.uint8, mjrf.PixelFormat.PIXEL_FORMAT_RGB8),
                ("depth", np.float32, mjrf.PixelFormat.PIXEL_FORMAT_R32F),
            ):
                if not any(getattr(camera, kind) for camera in cameras):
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
        self, sample: WorldState, camera_ids: tuple[str, ...]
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
            # Each due subset is anchored at the atlas's upper-right corner, so the largest viewport X/Y in OpenGL stays the same whichever cameras are due.
            shift_right = atlas.shape[1] - max(left + width for left, _, width, _ in rects.values())
            shift_up = -min(top for _, top, _, _ in rects.values())
            rects = {
                name: (left + shift_right, top + shift_up, width, height)
                for name, (left, top, width, height) in rects.items()
            }
            views = []
            cameras = {}
            for name, (left, top, width, height) in rects.items():
                camera = mujoco.MjvCamera()
                camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
                camera.fixedcamid = self._camera_ids[name]
                cameras[name] = gl_camera = mujoco.mjv_camera2GLCamera(model, data, camera)
                request = mjrf.RenderRequest()
                request.scene = self._scene
                request.target = self._targets[kind]
                request.viewport.left = left
                request.viewport.bottom = atlas.shape[0] - top - height
                request.viewport.width = width
                request.viewport.height = height
                # Built field by field: MuJoCo 4's own conversion drops an off-center principal point.
                request.camera = mjrf.Camera(
                    pos=gl_camera.pos,
                    forward=gl_camera.forward,
                    up=gl_camera.up,
                    frustum_bottom=gl_camera.frustum_bottom,
                    frustum_top=gl_camera.frustum_top,
                    frustum_near=gl_camera.frustum_near,
                    frustum_far=gl_camera.frustum_far,
                    frustum_width=gl_camera.frustum_width,
                    frustum_center=gl_camera.frustum_center,
                    orthographic=gl_camera.orthographic,
                )
                request.post_processing = kind == "color"
                request.shadows = request.reflections = request.skybox = request.haze = False
                request.headlight = kind == "color" and bool(model.vis.headlight.active)
                request.headlight_intensity = self._cameras[name].headlight_intensity
                if kind == "depth":
                    request.draw_mode = mjrf.DrawMode.DRAW_MODE_DEPTH
                views.append(request)
            # MuJoCo 4.0's OpenGL backend reads back once per submission, so a channel's views share one atlas.
            frame = self._context.render(views, [self._reads[kind]])
            self._context.wait_for_frame(frame)
            for name, gl_camera in cameras.items():
                left, top, width, height = rects[name]
                pixels = atlas[top : top + height, left : left + width]
                rgb, depth = result[name]
                if kind == "color":
                    rgb = pixels
                else:
                    # Filament writes reversed projected Z (near 1, far 0), geometric with postprocessing and MSAA off: inverted here into optical-axis metres.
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


def _camera_prim_mount(
    scene: UsdModel, camera: CameraConfig, bodies: tuple[str, ...]
) -> tuple[str | None, NDArray[np.float64]]:
    """The body ``camera``'s USD Camera prim rides (None: the world) and the prim's fixed pose in it."""
    pxr = load_pxr()
    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "camera prims", root))
    frames = world_frame_prims(stage)
    names = {path: frame for frame, path in frames.items()}
    path = frames.get(camera.usd_frame_id)
    prim = stage.GetPrimAtPath("/" + path) if path else None
    if not prim or not prim.IsA(pxr.UsdGeom.Camera):
        raise ValueError(
            f"camera {camera.frame_id!r} draws from {camera.usd_frame_id!r}, which is not a "
            f"USD Camera prim of the composed scene"
        )
    projection = pxr.UsdGeom.Camera(prim).GetProjectionAttr().Get()
    if projection != pxr.UsdGeom.Tokens.perspective:
        raise ValueError(f"camera {camera.frame_id!r} is {projection}; only pinhole cameras render")
    transforms = pxr.UsdGeom.XformCache()

    def world(frame: Any) -> NDArray[np.float64]:
        # Gf is row-vector; a scaled ancestor leaves only its rotation.
        matrix = np.array(transforms.GetLocalToWorldTransform(frame), dtype=float).T
        u, _, vt = np.linalg.svd(matrix[:3, :3])
        matrix[:3, :3] = u @ vt
        return matrix

    carrier = prim
    while carrier and not carrier.IsPseudoRoot():
        body = names.get(str(carrier.GetPath())[1:])
        if body in bodies:
            return body, np.linalg.inv(world(carrier)) @ world(prim)
        carrier = carrier.GetParent()
    return None, world(prim)


def _load_lights(spec: mujoco.MjSpec, scene: UsdModel, dome_lux: float) -> None:
    """Import USD lighting omitted by MuJoCo 4.0's USD decoder, as the classic renderer's RGB strengths, each light on its rigid body; a dome of intensity 1 also lights as an image-based light of ``dome_lux`` (0: ambient only), and with one every other light is photometric, its radiance converted at the dome's rate."""
    pxr = load_pxr()
    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "camera lights", root))
    names = {path.lstrip("/"): frame for frame, path in world_frame_prims(stage).items()}
    transforms = pxr.UsdGeom.XformCache()
    # Each light's photometric strength per unit of the dome's, for when a dome turns the scene photometric.
    photometric: dict[str, float] = {}
    for prim in stage.Traverse():
        if not prim.HasAPI(pxr.UsdLux.LightAPI):
            continue
        if pxr.UsdGeom.Imageable(prim).ComputeVisibility() == pxr.UsdGeom.Tokens.invisible:
            continue
        dome = prim.IsA(pxr.UsdLux.DomeLight) or prim.GetTypeName() == "DomeLight_1"
        panel = prim.IsA(pxr.UsdLux.RectLight) or prim.IsA(pxr.UsdLux.DiskLight)
        if not (
            dome or panel or prim.IsA(pxr.UsdLux.DistantLight) or prim.IsA(pxr.UsdLux.SphereLight)
        ):
            raise ValueError(
                f"MuJoCo camera cannot render USD light {prim.GetPath()}: {prim.GetTypeName()}"
            )
        light = pxr.UsdLux.LightAPI(prim)
        transform = transforms.GetLocalToWorldTransform(prim)
        parent = prim.GetParent()
        while parent and not parent.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            parent = parent.GetParent()
        body = spec.worldbody
        if parent:
            path = str(parent.GetPath()).lstrip("/")
            name = names.get(path, path)
            body = spec.body(name)
            transform = transform * transforms.GetLocalToWorldTransform(parent).GetInverse()
        color = np.asarray(light.GetColorAttr().Get(), dtype=float)
        if light.GetEnableColorTemperatureAttr().Get():
            color *= pxr.UsdLux.BlackbodyTemperatureAsRgb(light.GetColorTemperatureAttr().Get())
        strength = float(light.GetIntensityAttr().Get()) * 2 ** float(light.GetExposureAttr().Get())
        if dome:
            # Approximate the environment by its authored diffuse ambient light.
            spec.worldbody.add_light(
                name=str(prim.GetPath()),
                type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                dir=(0.0, 0.0, -1.0),
                diffuse=np.zeros(3),
                specular=np.zeros(3),
                ambient=color * strength * float(light.GetDiffuseAttr().Get()),
                castshadow=False,
            )
            image_intensity = dome_lux * strength * float(light.GetDiffuseAttr().Get())
            # A dark dome (or dome_lux 0) adds no image light, so it leaves the other lights as they are.
            if image_intensity <= 0:
                continue
            # Filament ignores ambient light, so the dome also lights every direction as an image-based light of its color.
            texture = spec.add_texture(
                name=f"{prim.GetPath()}/environment",
                type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                # One texel: the texture is a single flat color.
                width=1,
                height=1,
                rgb1=np.clip(color, 0.0, 1.0),
                rgb2=np.clip(color, 0.0, 1.0),
            )
            spec.worldbody.add_light(
                name=f"{prim.GetPath()}/image",
                type=mujoco.mjtLightType.mjLIGHT_IMAGE,
                texture=texture.name,
                intensity=image_intensity,
                castshadow=False,
            )
            continue
        directional = prim.IsA(pxr.UsdLux.DistantLight)
        shaping = pxr.UsdLux.ShapingAPI(prim)
        cone = shaping.GetShapingConeAngleAttr().Get() if shaping else None
        if panel:
            # MuJoCo has no area emitter: one spot at the panel's centre keeps its position, emitting hemisphere (-Z) and relative power.
            cone = _HEMISPHERE_DEG if cone is None else min(_HEMISPHERE_DEG, float(cone))
            if not light.GetNormalizeAttr().Get():
                if prim.IsA(pxr.UsdLux.RectLight):
                    rect = pxr.UsdLux.RectLight(prim)
                    area = float(rect.GetWidthAttr().Get()) * float(rect.GetHeightAttr().Get())
                else:
                    area = math.pi * float(pxr.UsdLux.DiskLight(prim).GetRadiusAttr().Get()) ** 2
                x = transform.TransformDir(pxr.Gf.Vec3d(1, 0, 0))
                y = transform.TransformDir(pxr.Gf.Vec3d(0, 1, 0))
                strength *= area * pxr.Gf.Cross(x, y).GetLength()
        # Radiance times the emitter's solid angle (a sun) or projected area (a bulb); a panel's strength already has its area.
        emitter = strength * float(light.GetDiffuseAttr().Get()) * float(np.max(color))
        if directional:
            half_angle = math.radians(float(pxr.UsdLux.DistantLight(prim).GetAngleAttr().Get())) / 2
            # A normalized sun's strength is already its irradiance, and so is a point-like (zero-angle) one's.
            if not light.GetNormalizeAttr().Get() and half_angle > 0:
                emitter *= 2 * math.pi * (1 - math.cos(half_angle))
        elif not panel and not light.GetNormalizeAttr().Get():
            emitter *= math.pi * float(pxr.UsdLux.SphereLight(prim).GetRadiusAttr().Get()) ** 2
        photometric[str(prim.GetPath())] = emitter / math.pi
        shadow = pxr.UsdLux.ShadowAPI(prim)
        casts_shadow = shadow.GetShadowEnableAttr().Get() if shadow else True
        kind = (
            mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
            if directional
            else mujoco.mjtLightType.mjLIGHT_SPOT
            if cone is not None
            else mujoco.mjtLightType.mjLIGHT_POINT
        )
        body.add_light(
            name=str(prim.GetPath()),
            type=kind,
            pos=tuple(transform.ExtractTranslation()),
            dir=tuple(transform.TransformDir(pxr.Gf.Vec3d(0, 0, -1))),
            diffuse=color * strength * float(light.GetDiffuseAttr().Get()),
            specular=color * strength * float(light.GetSpecularAttr().Get()),
            cutoff=float(cone) if cone is not None else _HEMISPHERE_DEG,
            attenuation=(1, 0, 1) if not directional else (1, 0, 0),
            castshadow=bool(casts_shadow),
        )
    if any(light.type == mujoco.mjtLightType.mjLIGHT_IMAGE for light in spec.lights):
        # A dome's image light turns Filament photometric, which darkens zero-intensity lights and scales diffuse (kept as hue) by intensity.
        for light in spec.lights:
            brightness = float(np.max(light.diffuse))
            if light.name in photometric and brightness > 0:
                light.intensity = dome_lux * photometric[light.name]
                light.diffuse = np.asarray(light.diffuse) / brightness


def _serve(connection_fd: int, pixels_fd: int) -> None:
    connection = Connection(connection_fd)
    memory = None
    images: dict[str, tuple[NDArray[np.uint8], NDArray[np.float32]]] = {}
    scene, cameras, dome_lux = connection.recv()
    renderer = _NativeMujocoRenderer(dome_lux)
    try:
        renderer.load(scene, cameras)
        memory = mmap.mmap(pixels_fd, os.fstat(pixels_fd).st_size)
        os.close(pixels_fd)
        images = _shared_views(memory, cameras)
        connection.send((True, None))
        while True:
            encoded, names = connection.recv()
            result = renderer.render(WorldState.lcm_decode(encoded), names)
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
