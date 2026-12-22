# Copyright 2025-2026 Dimensional Inc.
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

import time

from pydantic import Field
import reactivex as rx

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.global_config import global_config
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.hardware.sensors.camera.spec import OPTICAL_ROTATION
from dimos.hardware.sensors.camera.webcam import Webcam, WebcamConfig
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, sharpness_barrier
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.spec import perception
from dimos.visualization.vis_module import vis_module

_DEFAULT_BASE_LINK = "base_link"
_DEFAULT_CAMERA_LINK = "camera_link"


def _camera_frame(namespace: str, prefix: str | None, name: str | None) -> str:
    """Resolve local camera names before applying the robot namespace."""

    def parts(path: str | None) -> list[str]:
        return [part for part in (path or "").split("/") if part]

    robot, local, frame = parts(namespace), parts(prefix), parts(name)
    if robot and frame[: len(robot)] == robot:
        return "/".join(frame)
    if local[: len(robot)] == robot:
        local = local[len(robot) :]
    if frame[: len(local)] == local:
        local = []
    return "/".join(robot + local + frame)


def default_transform() -> Transform:
    return Transform(
        translation=Vector3(0.0, 0.0, 0.0),
        rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
        frame_id=_DEFAULT_BASE_LINK,
        child_frame_id=_DEFAULT_CAMERA_LINK,
    )


class WebcamModuleConfig(ModuleConfig):
    frame_id: str = _DEFAULT_CAMERA_LINK
    transform: Transform | None = Field(default_factory=default_transform)
    hardware: WebcamConfig = Field(default_factory=WebcamConfig)
    frequency: float = 0.0  # Hz, 0 means no limit


class WebcamModule(Module, perception.Camera):
    config: WebcamModuleConfig
    color_image: Out[Image]
    camera_info: Out[CameraInfo]
    tf: Out[TFMessage]

    _camera: Webcam | None = None

    @rpc
    def start(self) -> None:
        super().start()

        hardware = self.config.hardware.model_dump()
        # An external TF publisher only knows the explicitly configured prefixes.
        namespace = self.namespace if self.config.transform is not None else ""
        prefix = _camera_frame(
            namespace, self.config.frame_id_prefix, self.config.hardware.frame_id_prefix
        )
        hardware["frame_id_prefix"] = prefix or None
        camera = Webcam(**hardware)
        self._camera = camera

        stream = camera.image_stream()

        if self.config.frequency > 0:
            stream = stream.pipe(sharpness_barrier(self.config.frequency))

        self.register_disposable(
            stream.subscribe(self.color_image.publish),
        )

        self.register_disposable(
            rx.interval(1.0).subscribe(lambda _: self.publish_metadata()),
        )

    def publish_metadata(self) -> None:
        camera = self._camera
        if camera is None:
            return
        camera_info = camera.camera_info.with_ts(time.time())
        # A saved calibration can still carry the original camera's frame.
        camera_info.frame_id = camera.optical_frame_id
        self.camera_info.publish(camera_info)

        mount = self.config.transform
        if mount is None:
            return

        def resolve_child(name: str, *, from_mount: bool) -> str:
            if name in ("", "unset", _DEFAULT_CAMERA_LINK):
                return camera.prefixed_frame(_DEFAULT_CAMERA_LINK)
            if name == "camera_optical":
                return camera_info.frame_id
            # A bare mount child is camera-local. Qualified paths and module overrides
            # already name the link independently of the hardware prefix.
            if from_mount and "/" not in name:
                return camera.prefixed_frame(name)
            return _camera_frame(self.namespace, self.config.frame_id_prefix, name)

        # Only the mount determines whether the pose already includes the optical rotation.
        link_id = resolve_child(mount.child_frame_id, from_mount=True)
        if self.config.frame_id != _DEFAULT_CAMERA_LINK:
            override = resolve_child(self.config.frame_id, from_mount=False)
            if camera_info.frame_id not in (link_id, override):
                link_id = override

        # The default base belongs to the robot. A custom parent may be global.
        parent = mount.frame_id
        if parent == _DEFAULT_BASE_LINK:
            parent = _camera_frame(self.namespace, None, parent)
        camera_link = Transform(
            translation=Vector3(mount.translation),
            rotation=Quaternion(mount.rotation),
            frame_id=parent,
            child_frame_id=link_id,
            ts=camera_info.ts,
        )
        if link_id == camera_info.frame_id:
            # The supplied mount already targets the optical frame.
            self.tf.publish(TFMessage(camera_link))
            return

        camera_optical = Transform(
            translation=Vector3(0.0, 0.0, 0.0),
            rotation=Quaternion(OPTICAL_ROTATION),
            frame_id=camera_link.child_frame_id,
            child_frame_id=camera_info.frame_id,
            ts=camera_link.ts,
        )

        self.tf.publish(TFMessage(camera_link, camera_optical))

    @rpc
    def stop(self) -> None:
        camera = self._camera
        self._camera = None
        if camera is not None:
            camera.stop()
        super().stop()


demo_camera = autoconnect(
    WebcamModule.blueprint(),
    vis_module(viewer_backend=global_config.viewer),
)
