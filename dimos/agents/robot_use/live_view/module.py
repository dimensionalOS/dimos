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

"""``LiveViewModule``: a web page that shows a robot-use harness as it runs.

It shows the agent's turns as they stream (thinking, text, tool calls and their results),
the cameras with the robot API's segmentation outlines, the arm in 3-D from its joint
readings, the joints (measured, commanded, effort) and the robot API's calls with their
measurements. It follows:

- its streams: ``<camera>_image`` and ``<camera>_camera_info`` for every camera a subclass
  declares, ``coordinator_joint_state``, ``coordinator_joint_command`` and ``tf``;
- the robot API's newest episode log (``events.jsonl`` under ``episodes_dir``);
- the agent gateway's conversations (through ``frontends/watch/watch.ts``, run with Node).

It only reads: it sends nothing to the robot or the agent.
"""

from __future__ import annotations

from collections.abc import Callable
import functools
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import Field
from reactivex.disposable import Disposable

from dimos.agents.robot_use.live_view.scene import ArmScene
from dimos.agents.robot_use.live_view.server import LiveViewServer, LiveViewSettings
from dimos.agents.robot_use.live_view.sources import default_gateway_socket
from dimos.agents.robot_use.robot_use_module import DEFAULT_LOG_DIR
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.tf.tf import TF
from dimos.robot.assets.model import RobotModel
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class LiveViewConfig(ModuleConfig):
    """Where the live view is served and what it follows.

    Attributes:
        host, port: Where the page is served (``http://host:port/``).
        title: The page's title.
        cameras: The cameras shown, in order; None: every camera input.
        episodes_dir: The robot API's episode logs.
        gateway_sockets: The agent gateways to follow, first found first; empty follows none.
        model: The arm drawn in 3-D; None draws none.
        base_xyz: Where the model's root sits in the world.
        tip_frame: The model's frame marked as the grasp point.
        world_frame: The tf frame cameras are posed in.
        max_fps, max_width, jpeg_quality: How camera pictures are sent to browsers.
        joint_hz: Most joint updates per second sent to browsers.
    """

    host: str = "127.0.0.1"
    port: int = 7790
    title: str = "Robot live view"
    cameras: list[str] | None = None
    episodes_dir: Path = DEFAULT_LOG_DIR
    gateway_sockets: list[Path] = Field(default_factory=lambda: [default_gateway_socket()])
    model: RobotModel | None = None
    base_xyz: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])
    tip_frame: str = ""
    world_frame: str = "world"
    max_fps: float = 12.0
    max_width: int = 1280
    jpeg_quality: int = 72
    joint_hz: float = 30.0


class LiveViewModule(Module):
    """Serves the live view page; subclasses add ``<camera>_image`` and
    ``<camera>_camera_info`` inputs for their cameras."""

    config: LiveViewConfig

    coordinator_joint_state: In[JointState]
    coordinator_joint_command: In[JointState]
    tf: In[TFMessage]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._server: LiveViewServer | None = None
        self._tf: TF | None = None

    @property
    def camera_names(self) -> list[str]:
        """Every ``<camera>_image`` input with a ``<camera>_camera_info`` one, or the
        configured cameras among them."""
        inputs = self.inputs
        found = [
            name[: -len("_image")]
            for name in inputs
            if name.endswith("_image") and f"{name[: -len('_image')]}_camera_info" in inputs
        ]
        if self.config.cameras is None:
            return found
        return [name for name in self.config.cameras if name in found]

    @rpc
    def start(self) -> None:
        super().start()
        config = self.config
        scene = None
        if config.model is not None:
            base = np.eye(4)
            base[:3, 3] = config.base_xyz
            scene = ArmScene(config.model, base, config.tip_frame)
        self._tf = TF(self.tf)
        self._own(self._tf.dispose)
        self._server = LiveViewServer(
            LiveViewSettings(
                cameras=self.camera_names,
                episodes_dir=config.episodes_dir,
                gateway_sockets=config.gateway_sockets,
                title=config.title,
                host=config.host,
                port=config.port,
                max_fps=config.max_fps,
                max_width=config.max_width,
                jpeg_quality=config.jpeg_quality,
                joint_hz=config.joint_hz,
                world_frame=config.world_frame,
            ),
            scene=scene,
            lookup=self._lookup,
        )
        self._server.start()
        server = self._server
        for camera in self.camera_names:
            image: In[Image] = getattr(self, f"{camera}_image")
            info: In[CameraInfo] = getattr(self, f"{camera}_camera_info")
            self._own(image.subscribe(self._on_image(server, camera)))
            self._own(info.subscribe(functools.partial(server.on_camera_info, camera)))
        self._own(
            self.coordinator_joint_state.subscribe(
                lambda msg: server.on_joint_state(
                    msg.name, msg.position, msg.velocity, msg.effort, msg.ts
                )
            )
        )
        self._own(
            self.coordinator_joint_command.subscribe(
                lambda msg: server.on_joint_command(msg.name, msg.position, msg.ts)
            )
        )

    @rpc
    def stop(self) -> None:
        if self._server is not None:
            self._server.stop()
            self._server = None
        super().stop()

    @rpc
    def url(self) -> str:
        """The page's address."""
        return f"http://{self.config.host}:{self.config.port}/"

    def _own(self, dispose: Callable[[], None]) -> None:
        self.register_disposable(Disposable(dispose))

    def _on_image(self, server: LiveViewServer, camera: str) -> Callable[[Image], None]:
        def handle(image: Image) -> None:
            server.on_image(camera, image.to_bgr().as_numpy(), image.ts)

        return handle

    def _lookup(self, parent: str, child: str) -> Any:
        if self._tf is None:
            return None
        transform = self._tf.get(parent, child, warn=False)
        return None if transform is None else transform.to_matrix()
