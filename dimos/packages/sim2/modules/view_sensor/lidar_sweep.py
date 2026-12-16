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

"""A SimLidar's whole sweep in Rust: its pattern's directions, the cast into its RayScene, dropout, range noise and the points, with the GIL released."""

from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.packages.sim2.modules.view_sensor.native import ray_scene_native
from dimos.packages.sim2.modules.view_sensor.ray_scene import RayScene
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sensors.lidar import SimLidar
from dimos.simulation.sensors.mid360 import pattern as mid360


class LidarSweep:
    """`lidar`'s sweeps as SimLidar.cast makes them (same rays, same returns, noise from the seed in Rust's generator); SimLidar casts what Rust does not, another raycaster or a mount's occlusion."""

    def __init__(self, lidar: SimLidar) -> None:
        self._simlidar = lidar
        self._native: Any = None
        if isinstance(lidar.raycaster, RayScene) and lidar.occlusion is None:
            self._scene = lidar.raycaster
            # SimLidar's first point index, drawn from its seed when it was made.
            args = (lidar.returns, lidar.seed, lidar._k, lidar.lens_height)
            self._native = _native_lidar(lidar.pattern, args)

    def cast(
        self,
        origin: NDArray[np.float64],
        world_from_sensor: NDArray[np.float64],
        n: int,
        keep_every: int = 1,
    ) -> NDArray[np.float32]:
        """Every keep_every-th of the pattern's next n points cast, as sensor-frame returns."""
        if self._native is None:
            return self._simlidar.cast(origin, world_from_sensor, n, keep_every)
        points: NDArray[np.float32] = self._native.sweep(
            self._scene.native,
            [float(x) for x in origin],
            np.ascontiguousarray(world_from_sensor, dtype=np.float64),
            n,
            keep_every,
            self._scene.poses(),
        )
        return points


def _native_lidar(pattern: object, args: tuple[Any, ...]) -> Any:
    """The Rust lidar firing `pattern`'s rays, from the pattern's own tables."""
    native = ray_scene_native().Lidar
    if isinstance(pattern, airy.AiryPattern):
        return native.spinning(
            list(airy._ELEVATION), list(airy._AZIMUTH_OFFSET), airy.AZIMUTH_STEPS, *args
        )
    if isinstance(pattern, mid360.Mid360Pattern):
        return native.harmonic(
            mid360.POINT_RATE,
            mid360.CHANNELS,
            pattern.freq_fast,
            pattern.freq_slow,
            pattern.order_fast,
            pattern.order_slow,
            [int(m) for m in pattern._m_idx],
            [int(q) for q in pattern._q_idx],
            pattern._folded,
            *args,
        )
    raise TypeError(f"no Rust sweep fires a {type(pattern).__name__}")
