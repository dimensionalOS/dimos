# Copyright 2026-2027 Dimensional Inc.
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

"""The Airy twin's returns, as its native lidar is configured with them."""

import numpy as np

from dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy import M20AirySimConfig
from dimos.sim2.sensors.lidar.airy import AiryReturns
from dimos.sim2.sensors.lidar.modules.native import lidar_fields


def test_detection_range_grows_as_the_root_of_reflectivity_up_to_the_spec():
    model = AiryReturns().model
    np.testing.assert_allclose(
        model.detection_range([0.1, 0.2, 0.4, 0.9]), [30, 30 * 2**0.5, 60, 60]
    )


def test_the_twins_surface_reflectivity_sets_its_native_lidars_range():
    for reflectivity, reach in ((0.1, 30.0), (0.4, 60.0)):
        sensor = M20AirySimConfig.model_validate({"surface_reflectivity": reflectivity}).sensor
        fields = lidar_fields(sensor)
        assert (fields["pattern"], fields["keep_every"]) == ("airy", 2)
        # The native lidar's detection range: reference_range_m scaled by the root of the reflectivity ratio, up to max_range.
        scaled = fields["reference_range_m"] * np.sqrt(
            fields["default_reflectivity"] / fields["reference_reflectivity"]
        )
        assert min(scaled, fields["max_range"]) == np.float64(reach)
