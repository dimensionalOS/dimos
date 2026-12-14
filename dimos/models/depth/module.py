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

"""A depth camera made of a colour camera and a depth model.

``DepthEstimatorModule`` reads a camera's ``color_image`` and publishes ``depth_image``, the
picture's depth from a monocular depth model (``DepthEstimator``, Depth Anything V2): the
size of the picture, in its frame and with its stamp, as a depth camera's depth aligned to
colour. The default model gives metres, but its scale can be off by 2x (consistent
locally); users that know a surface in the picture can correct that
(``dimos.perception.localize.rgb.depth_top`` rescales to the table around an object).

    autoconnect(
        WebcamModule.blueprint(instance_name="cam"),
        DepthEstimatorModule.blueprint(),
    )
"""

from __future__ import annotations

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.models.depth.depth_estimator import METRIC_INDOOR_SMALL, DepthEstimator
from dimos.msgs.sensor_msgs.Image import Image


class DepthEstimatorModuleConfig(ModuleConfig):
    #: A Hugging Face depth estimation model; the default gives metres.
    model_name: str = METRIC_INDOOR_SMALL
    #: ``cuda``, ``mps`` or ``cpu``; None takes the first there is.
    device: str | None = None


class DepthEstimatorModule(Module):
    """Publishes the depth of each picture it can keep up with (the newest first)."""

    config: DepthEstimatorModuleConfig

    color_image: In[Image]
    depth_image: Out[Image]

    _estimator: DepthEstimator | None = None

    @rpc
    def start(self) -> None:
        super().start()
        self._estimator = DepthEstimator(
            self.depth_image.publish, device=self.config.device, model_name=self.config.model_name
        )
        self._estimator.start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._estimator.submit)))

    @rpc
    def stop(self) -> None:
        if self._estimator is not None:
            self._estimator.stop()
            self._estimator = None
        super().stop()
