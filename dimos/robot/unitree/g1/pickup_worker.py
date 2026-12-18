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

import os
from pathlib import Path
from typing import Any, ClassVar

from dimos.autoresearch.artifact import digest
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.unitree.g1.onboard_workspace import HEAD_RGBD, simulated_head_mount
from dimos.robot.unitree.g1.pickup_policy import PickupPolicy, PickupRequest, PickupResponse


class PickupWorkerConfig(ModuleConfig):
    pickup_onnx: Path | None = None


class PickupWorker(Module):
    """Run the depth model independently of trajectory generation and motor delivery."""

    dedicated_worker: ClassVar[bool] = True
    config: PickupWorkerConfig
    depth_image: In[Image]
    pickup_request: In[PickupRequest]
    pickup_response: Out[PickupResponse]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._sha256: str | None = None
        self._execution_id: str | None = None
        self._frames = 0
        self._requests = 0
        self._decisions = 0

    @rpc
    def start(self) -> None:
        super().start()
        path = self.config.pickup_onnx
        if path is None:
            return

        lens = HEAD_RGBD
        mount = simulated_head_mount(lens.frame_id)
        self._policy = PickupPolicy(
            path,
            mount.origin_m,
            mount.rotation_xyzw,
            (lens.fx, lens.fy, lens.cx, lens.cy),
        )
        self._sha256 = digest(path)
        # Both inputs use the module's serial event loop and latest-only delivery.
        self.process_observable(self.depth_image.pure_observable(), self._depth)
        self.process_observable(self.pickup_request.pure_observable(), self._request)

    async def _depth(self, image: Image) -> None:
        # SimCamera supplies float32 metres. Only differences of capture times matter.
        self._policy.depth(image.data, image.ts)
        self._frames += 1

    async def _request(self, request: PickupRequest) -> None:
        self._requests += 1
        self._execution_id = request.execution_id

        response = self._policy.infer(request)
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
            "pickup_requests": self._requests,
            "pickup_decisions": self._decisions,
            "decision": self._policy.decisions if self._execution_id is not None else 0,
        }
