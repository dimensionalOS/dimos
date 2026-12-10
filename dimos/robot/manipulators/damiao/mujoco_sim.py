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

"""The MuJoCo sim a Damiao robot runs in under ``--simulation``."""

import math
import time
from typing import Any, ClassVar

import mujoco
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.simulation.engines.mujoco_engine import MujocoEngine
from dimos.simulation.engines.mujoco_sim_module import MujocoSimModule, MujocoSimModuleConfig


class DamiaoMujocoSimConfig(MujocoSimModuleConfig):
    # The MJCF cameras to render at width x height pixels, fps times a second.
    cameras: list[str] = Field(default_factory=list)


class DamiaoMujocoSim(MujocoSimModule):
    """MujocoSimModule in a worker process of its own, rendering the rig's cameras.

    Importing mujoco while another thread of the same process imports open3d
    (as the planner's start-up does) can deadlock that process. Each camera in
    ``config.cameras`` publishes on ``<name>_color_image`` and ``<name>_camera_info``.
    """

    config: DamiaoMujocoSimConfig
    dedicated_worker: ClassVar[bool] = True
    # The cameras a Damiao rig carries: one over the table and one per wrist.
    overhead_color_image: Out[Image]
    overhead_camera_info: Out[CameraInfo]
    left_wrist_color_image: Out[Image]
    left_wrist_camera_info: Out[CameraInfo]
    right_wrist_color_image: Out[Image]
    right_wrist_camera_info: Out[CameraInfo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        # name -> (camera id, its port pair, intrinsics); set once the engine is up.
        self._cameras: dict[str, tuple[int, Out[Image], Out[CameraInfo], CameraInfo]] = {}
        self._renderers: dict[str, mujoco.Renderer] = {}
        # What a real camera sees: no sites (grasp frames and the like).
        self._scene_option = mujoco.MjvOption()
        self._scene_option.sitegroup[:] = 0  # type: ignore[attr-defined]
        self._next_render = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        assert self._engine is not None
        model, width, height = self._engine.model, self.config.width, self.config.height
        cameras = {}
        for name in self.config.cameras:
            # The robot's MJCF is attached under a "/" prefix; the world's cameras have none.
            cam_id = max(
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, candidate)
                for candidate in (name, f"/{name}")
            )
            if cam_id < 0:
                raise ValueError(f"the MuJoCo scene has no camera {name!r}")
            fy = height / (2.0 * math.tan(math.radians(float(model.cam_fovy[cam_id])) / 2.0))
            info = CameraInfo.from_intrinsics(
                fx=fy,
                fy=fy,
                cx=width / 2.0,
                cy=height / 2.0,
                width=width,
                height=height,
                frame_id=f"{name}_color_optical_frame",
            )
            ports = getattr(self, f"{name}_color_image"), getattr(self, f"{name}_camera_info")
            cameras[name] = (int(cam_id), *ports, info)
        self._cameras = cameras

    @rpc
    def stop(self) -> None:
        super().stop()
        for renderer in self._renderers.values():
            renderer.close()
        self._renderers.clear()

    def _publish_shm_and_lcm(self, engine: MujocoEngine) -> None:
        super()._publish_shm_and_lcm(engine)
        now = time.time()
        if not self._cameras or now < self._next_render:
            return
        # Keep the rate when a render runs late; a whole interval behind, restart from now.
        self._next_render += 1.0 / self.config.fps
        if self._next_render < now:
            self._next_render = now + 1.0 / self.config.fps
        for name, (cam_id, image_port, info_port, info) in self._cameras.items():
            renderer = self._renderers.get(name)
            if renderer is None:
                # Made here, on the sim thread, which then owns its GL context.
                renderer = mujoco.Renderer(engine.model, self.config.height, self.config.width)
                self._renderers[name] = renderer
            renderer.update_scene(engine.data, camera=cam_id, scene_option=self._scene_option)
            image_port.publish(
                Image(
                    data=renderer.render(), format=ImageFormat.RGB, frame_id=info.frame_id, ts=now
                )
            )
            info_port.publish(info.with_ts(now))
