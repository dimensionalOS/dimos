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

"""sim2's camera: the Rust sim2_camera binary (dimos-sim2-camera) as a NativeModule, reading WorldState, drawing with usdcam and publishing H.264 directly, no Python pixel relay. Its scene is staged by staging.stage_usdcam_scene once its blueprint's simulator has started."""

from __future__ import annotations

from dataclasses import replace
from typing import Any, ClassVar

import numpy as np
from pydantic import Field, PositiveFloat, PositiveInt

from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.hardware.hardware_module import Mount
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import when_scene_modules_started
from dimos.sim2.devices import meeting, on_mount, when_native_world_loaded
from dimos.sim2.protocols.devices import SimulatedWorldSpec
from dimos.sim2.sensors.camera.config import USD_CAMERA, CameraConfig
from dimos.sim2.sensors.camera.host_vulkan import host_vulkan_env
from dimos.sim2.sensors.camera.modules.camera import SimCameraDevice
from dimos.sim2.sensors.camera.staging import CameraMount, stage_usdcam_scene
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Identity 4x4, row-major, flattened: a world-mounted camera's mount_offset default.
_IDENTITY_4X4 = tuple(float(x) for x in np.eye(4).flatten())


class NativeCameraConfig(NativeModuleConfig):
    """The streamed fields are set by staged_camera_config() (by hand, or by NativeCamera.start() once its blueprint's simulator has started); the staging fields below that (``Field(exclude=True)``) drive that staging and never reach the Rust process."""

    source_dir: str | None = "packages/dimos-simulation/crates/dimos-sim2-camera"
    # nix (not plain cargo): ffmpeg-sys-next needs FFmpeg's dev libs, which crate.nix supplies on every machine, not just one with them installed system-wide.
    executable: str = "result/bin/sim2_camera"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-sim2-camera"
    stdin_config: bool = True

    # frame_id is a module base field, which a native config sends only when it opts in.
    base_fields: frozenset[str] = frozenset({"frame_id"})
    usd: str = ""
    bodies: list[str] = []
    # Each of bodies' prim path in usd, in the same order (a namespaced body's differs from its name).
    body_prims: list[str] = []
    hidden: list[int] = []
    frame_id: str = ""
    width: int = 0
    height: int = 0
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    # ROS's CameraInfo name for this lens's distortion ("plumb_bob" or "equidistant"/fisheye).
    distortion_model: str = "plumb_bob"
    distortion: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    hz: float = 0.0
    # -1 for a world-mounted camera, else an index into `bodies`.
    mount_body: int = -1
    mount_offset: tuple[float, ...] = _IDENTITY_4X4
    # usdcam's cache cap, GB; 0 keeps usdcam's own default.
    cache_max_gb: float = 0.0
    # "" tries NVENC, then VideoToolbox, then libx264, in that order.
    h264_encoder: str = ""
    # 0 leaves the bitrate to the encoder's own rate control; a robot's blueprint sets its real encoder's.
    h264_bitrate_bps: int = 0
    h264_gop: int = 0
    h264_threads: int = 0
    h264_preset: str = "veryfast"
    h264_nvenc_preset: str = "p1"
    h264_low_latency: bool = True
    h264_peak_bitrate_ratio: float = 1.25
    # Frames that may wait between drawing and encoding; raise it if the encoder stalls.
    queued_frames: PositiveInt = 8
    # Seconds of frames one "camera frames" log line (fps, draw and encode ms) sums: shorter shows a brief slow stretch, longer smooths single slow frames.
    timing_log_s: PositiveFloat = 10.0

    # Below: staging knobs (stage_usdcam_scene's), read by start() once the simulator's world is up; never sent to Rust.
    usd_frame_id: str = Field(default="", exclude=True)
    environment: str | None = Field(default=None, exclude=True)
    hide_camera_bodies: bool = Field(default=True, exclude=True)
    bake: bool = Field(default=False, exclude=True)
    bake_lamps_per_texel: int | None = Field(default=None, exclude=True)
    bake_texels_per_meter: float | None = Field(default=None, exclude=True)


class NativeCamera(NativeModule):
    """One camera's sim2 twin, fully in the Rust process: no raw frames cross into Python. Its scene (``usd``, ``bodies``, its mount) is staged once its blueprint's simulator has started, as ``Sim2LidarNative`` stages its scene cache."""

    config: NativeCameraConfig
    # Ready once the process has loaded the scene into usdcam: the world starts only then (SimulatedSensorSpec).
    ready_when_started: ClassVar[bool] = False
    observations: In[WorldState]
    color_image: Out[CompressedVideo]
    camera_info: Out[CameraInfo]
    # The process's one message once it has tried to load the scene.
    camera_loaded: Out[Bool]
    _loaded_world = False

    @rpc
    def has_loaded_world(self) -> bool:
        return self._loaded_world

    def _on_loaded_world(self) -> None:
        self._loaded_world = True
        self.announce_ready()

    def _spawn_env(self) -> dict[str, str]:
        # The host's NVIDIA Vulkan driver, which the nix-built binary cannot find on its own: only the camera process gets it, as nix itself (the build) breaks on the host's libraries.
        return {**super()._spawn_env(), **host_vulkan_env()}

    @rpc
    def start(self) -> None:
        # Heard before the process launches, so its one message cannot be missed.
        when_native_world_loaded(self, self.camera_loaded, self._on_loaded_world, self._fail)
        if self.config.usd:
            # Staged already (by hand, through staged_camera_config()): launch directly.
            super().start()
            return
        # The simulator's world exists only once it has started, so the process launches from there.
        Module.start(self)
        when_scene_modules_started(self, self._launch_on_world, self._fail)

    def _launch_on_world(self, modules: list[Any]) -> None:
        try:
            worlds = meeting(SimulatedWorldSpec, modules)
            if len(worlds) != 1:
                raise ValueError(
                    f"a native camera draws one simulator's world, found {len(worlds)}"
                )
            scene = UsdModel.from_layer(worlds[0].get_world_usd())
            camera = CameraConfig(
                self.config.frame_id,
                hz=self.config.hz,
                width=self.config.width,
                height=self.config.height,
                fx=self.config.fx,
                fy=self.config.fy,
                cx=self.config.cx,
                cy=self.config.cy,
                distortion_model=self.config.distortion_model,
                distortion=tuple(self.config.distortion),
                usd_frame_id=self.config.usd_frame_id,
            )
            staged = staged_camera_config(
                scene,
                camera,
                environment=self.config.environment,
                hide_camera_bodies=self.config.hide_camera_bodies,
                bake=self.config.bake,
                cache_max_gb=self.config.cache_max_gb or None,
                bake_lamps_per_texel=self.config.bake_lamps_per_texel,
                bake_texels_per_meter=self.config.bake_texels_per_meter,
            )
            for key, value in staged.items():
                setattr(self.config, key, value)
            # NativeModule.start would start Module again, so its launch steps run here.
            self._prepare_native()
            topics = self._collect_topics()
            self._launch(self._argv(topics), self._stdin_blob(topics))
        except Exception as error:
            self._fail(error)

    def _fail(self, error: BaseException) -> None:
        logger.error("Native camera failed to start", error=repr(error), exc_info=True)
        self._events.publish("module_crashed", error=error)


def staged_camera_config(
    scene: UsdModel,
    camera: CameraConfig,
    *,
    environment: str | None = None,
    hide_camera_bodies: bool = True,
    bake: bool = False,
    cache_max_gb: float | None = None,
    bake_lamps_per_texel: int | None = None,
    bake_texels_per_meter: float | None = None,
) -> dict[str, Any]:
    """The NativeCameraConfig fields for one camera in ``scene``: its staged usdcam scene, the bodies whose poses it reads and its mount."""
    usd, bodies, prims, mounts = stage_usdcam_scene(
        scene,
        (camera,),
        environment=environment,
        bake=bake,
        bake_lamps_per_texel=bake_lamps_per_texel,
        bake_texels_per_meter=bake_texels_per_meter,
    )
    mount: CameraMount = mounts[0]
    offset = tuple(float(x) for x in np.asarray(mount.offset, dtype=float).flatten())
    if len(offset) != len(_IDENTITY_4X4):
        raise ValueError("a camera's mount offset must be a 4x4 matrix")
    return {
        "usd": str(usd),
        "bodies": list(bodies),
        "body_prims": list(prims),
        "hidden": sorted({mount.body}) if hide_camera_bodies and mount.body is not None else [],
        "frame_id": camera.frame_id,
        "width": camera.width,
        "height": camera.height,
        "fx": camera.fx,
        "fy": camera.fy,
        "cx": camera.cx,
        "cy": camera.cy,
        "distortion_model": camera.distortion_model,
        "distortion": tuple(camera.distortion),
        "hz": camera.hz,
        "mount_body": -1 if mount.body is None else mount.body,
        "mount_offset": offset,
        "cache_max_gb": cache_max_gb or 0.0,
    }


def dynamic_native_camera_blueprint(
    camera: CameraConfig,
    *,
    environment: str | None = None,
    hide_camera_bodies: bool = True,
    bake: bool = False,
    cache_max_gb: float | None = None,
    bake_lamps_per_texel: int | None = None,
    bake_texels_per_meter: float | None = None,
    **h264: Any,
) -> Any:
    """NativeCamera.blueprint(...) for one camera, staged once its blueprint's own simulator has started (NativeCamera.start()), as a robot's cameras usually are: the scene is whatever that simulator composes, not one known here."""
    return NativeCamera.blueprint(
        frame_id=camera.frame_id,
        width=camera.width,
        height=camera.height,
        fx=camera.fx,
        fy=camera.fy,
        cx=camera.cx,
        cy=camera.cy,
        distortion_model=camera.distortion_model,
        distortion=tuple(camera.distortion),
        hz=camera.hz,
        usd_frame_id=camera.usd_frame_id,
        environment=environment,
        hide_camera_bodies=hide_camera_bodies,
        bake=bake,
        cache_max_gb=cache_max_gb or 0.0,
        bake_lamps_per_texel=bake_lamps_per_texel,
        bake_texels_per_meter=bake_texels_per_meter,
        **h264,
    )


def native_camera(
    mount: Mount,
    sensor: CameraConfig,
    *,
    instance_name: str = "camera",
    environment: str | None = None,
    bake: bool = False,
    **h264: Any,
) -> Blueprint:
    """A camera on ``mount``: a SimCameraDevice mounting its USD (camera_link, its USD Camera prim, its optical frame) and the NativeCamera that draws it, publishing ``color_image`` (H.264) and ``camera_info`` stamped in its optical frame, both under the mount's name as attach() puts one module; ``h264`` sets any NativeCameraConfig H.264 field."""
    atom = SimCameraDevice.attach(mount, instance_name=instance_name, sensor=sensor).blueprints[0]
    frames = SimCameraDevice.frame_ids_of(atom)
    camera = replace(sensor, frame_id=frames[sensor.frame_id], usd_frame_id=frames[USD_CAMERA])
    device = SimCameraDevice.blueprint(
        attached_to=mount.name, instance_name=instance_name, sensor=sensor
    )
    drawn = dynamic_native_camera_blueprint(
        camera,
        environment=environment,
        bake=bake,
        instance_name=f"{instance_name}_renderer",
        **h264,
    )
    return on_mount(autoconnect(device, drawn).solidify(), mount)
