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


"""A lidar's returns from its ReturnModel (``dimos.simulation.sensors.lidar``): blind range, detection range by target reflectivity, grazing dropout, range noise."""

from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.simulation.sensors.lidar import ReturnModel


@dataclass(frozen=True)
class LidarReturns:
    """sim2's RangeResponse for a ReturnModel; a GPU lidar reads the same ``model``."""

    model: ReturnModel

    def measure(
        self,
        ranges: NDArray[np.float64],
        cos_incidence: NDArray[np.float64],
        rng: np.random.Generator,
    ) -> NDArray[np.float64]:
        """Measured ranges (negative: no return) of hits on targets of the model's default_reflectivity."""
        model = self.model
        cosine = np.clip(np.abs(cos_incidence), 0.0, 1.0)
        reach = model.detection_range(model.default_reflectivity)
        keep = np.isfinite(ranges) & (ranges > model.blind_range) & (ranges <= reach)
        incidence = np.degrees(np.arccos(cosine))
        keep &= rng.random(len(ranges)) < np.interp(
            incidence, model.incidence_deg, model.incidence_p_return
        )
        noise = (
            np.hypot(model.noise_floor_m, model.noise_per_m * ranges)
            / np.maximum(cosine, model.min_cos_incidence) ** model.incidence_exponent
        )
        return np.where(keep, ranges + rng.normal(0.0, 1.0, len(ranges)) * noise, -1.0)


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
