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

"""A lidar's returns from its ReturnModel (``dimos.simulation.sensors.lidar``): blind range, detection range by target reflectivity, grazing dropout, range noise."""

from dataclasses import dataclass
from typing import Any

from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class LidarReturns:
    """A LidarConfig's response: the ReturnModel the native lidar casts with (response_fields)."""

    model: ReturnModel


def response_fields(model: ReturnModel) -> dict[str, Any]:
    """``Sim2LidarNativeConfig``'s falloff fields for any ``ReturnModel``: ``reference_range_m`` is never None (the native config takes no optional field), a concrete ``max_range`` standing in for "every target seen out to max_range" with ``reference_reflectivity`` forced to ``default_reflectivity`` so the scale factor is exactly 1."""
    no_scaling = model.reference_range_m is None
    return dict(
        noise_floor_m=model.noise_floor_m,
        noise_per_m=model.noise_per_m,
        incidence_exponent=model.incidence_exponent,
        min_cos_incidence=model.min_cos_incidence,
        incidence_deg=model.incidence_deg,
        incidence_p_return=model.incidence_p_return,
        reference_range_m=model.max_range if no_scaling else model.reference_range_m,
        reference_reflectivity=model.default_reflectivity
        if no_scaling
        else model.reference_reflectivity,
        default_reflectivity=model.default_reflectivity,
    )
