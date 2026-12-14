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

"""DepthEstimatorModule's wiring, with the model mocked."""

import numpy as np

from dimos.models.depth import module as depth_module
from dimos.models.depth.depth_estimator import METRIC_INDOOR_SMALL
from dimos.models.depth.module import DepthEstimatorModule
from dimos.msgs.sensor_msgs.Image import Image


def test_each_picture_goes_to_the_metric_model_and_its_depth_out(mocker) -> None:
    estimator = mocker.patch.object(depth_module, "DepthEstimator")
    module = DepthEstimatorModule()
    module.color_image = mocker.MagicMock()
    module.depth_image = mocker.MagicMock()
    picture = Image.from_numpy(np.zeros((4, 6, 3), np.uint8), ts=1.0)
    try:
        module.start()
        assert estimator.call_args.kwargs["model_name"] == METRIC_INDOOR_SMALL
        estimator.return_value.start.assert_called_once_with()
        # Pictures go to the model; what it makes goes out as depth_image.
        (on_picture,) = module.color_image.subscribe.call_args.args
        on_picture(picture)
        estimator.return_value.submit.assert_called_once_with(picture)
        publish = estimator.call_args.args[0]
        publish(picture)
        module.depth_image.publish.assert_called_once_with(picture)
    finally:
        module.stop()
    estimator.return_value.stop.assert_called_once_with()
