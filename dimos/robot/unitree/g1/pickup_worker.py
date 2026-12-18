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

"""Camera-rate Dex1 pickup decisions in a dedicated DimOS worker."""

from collections import deque
from dataclasses import replace
import os
from pathlib import Path
from typing import Any, ClassVar

import numpy as np

from dimos.autoresearch.artifact import digest
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.robot.unitree.g1.packing_sensors import PickupCameraInfo
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy, PickupRequest, PickupResponse


class PickupWorkerConfig(ModuleConfig):
    pickup_onnx: Path | None = None


class PickupWorker(Module):
    """Run the depth model independently of trajectory generation and motor delivery."""

    dedicated_worker: ClassVar[bool] = True
    config: PickupWorkerConfig
    depth_image: In[Image]
    pickup_camera: In[PickupCameraInfo]
    pickup_request: In[PickupRequest]
    pickup_response: Out[PickupResponse]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sha256: str | None = None
        self._execution_id: str | None = None
        self._images: deque[Image] = deque(maxlen=5)
        self._exposure: PickupCameraInfo | None = None
        self._registered: PickupCameraInfo | None = None
        self._policy: PickupPolicy | None = None
        self._frames = 0
        self._requests = 0
        self._decisions = 0

    @rpc
    def start(self) -> None:
        super().start()
        path = self.config.pickup_onnx
        if path is None:
            return

        self._sha256 = digest(path)
        self.process_observable(self.depth_image.pure_observable(), self._depth)
        self.process_observable(self.pickup_camera.pure_observable(), self._camera)
        self.process_observable(self.pickup_request.pure_observable(), self._request)

    async def _depth(self, image: Image) -> None:
        self._images.append(image)
        self._match()

    async def _camera(self, exposure: PickupCameraInfo) -> None:
        self._exposure = exposure
        self._match()

    def _match(self) -> None:
        # The two workers subscribe to the same depth channel. Camera info carries
        # that exact stamp and the pose interpolated at exposure, even during descent.
        exposure = self._exposure
        if exposure is None:
            return
        image = next((im for im in reversed(self._images) if im.ts == exposure.ts), None)
        if image is None:
            return
        lens, mount = exposure.lens, exposure.mount
        if image.frame_id != mount.optical_frame or image.data.shape != (lens.height, lens.width):
            raise ValueError("Pickup depth must match the registered head camera")
        if image.format == ImageFormat.DEPTH16:
            z = image.data.astype(np.float32) * np.float32(0.001)
        elif image.format == ImageFormat.DEPTH:
            z = image.data
        else:
            raise ValueError("Pickup requires aligned metric depth")
        if mount.depth_bias_m:
            z = np.where(z > 0, z - mount.depth_bias_m, 0)
        if self._policy is None:
            path = self.config.pickup_onnx
            assert path is not None
            self._policy = PickupPolicy(
                path, mount.origin_m, mount.rotation_xyzw, (lens.fx, lens.fy, lens.cx, lens.cy)
            )
        self._policy.depth(z, image.ts)
        self._registered = exposure
        self._exposure = None
        self._frames += 1

    async def _request(self, request: PickupRequest) -> None:
        self._requests += 1
        self._execution_id = request.execution_id
        if self._registered is None or self._policy is None:
            return
        response = self._policy.infer(replace(request, actual=self._registered.keypoints))
        if response is not None:
            self._decisions += 1
            self.pickup_response.publish(response)

    @rpc
    def pickup_enabled(self) -> bool:
        """Whether the blueprint selected a learned pickup model."""
        return self.config.pickup_onnx is not None

    @rpc
    def pickup_status(self) -> dict[str, Any]:
        """Report deployment identity, process totals and the current pick's decision count."""
        return {
            "pid": os.getpid(),
            "execution_id": self._execution_id,
            "pickup_sha256": self._sha256,
            "pickup_depth_frames": self._frames,
            "depth_stamp": self._registered.ts if self._registered else None,
            "pickup_requests": self._requests,
            "pickup_decisions": self._decisions,
            "decision": self._policy.decisions if self._policy is not None else 0,
        }
