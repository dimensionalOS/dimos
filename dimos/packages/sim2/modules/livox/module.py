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

"""A simulated Livox Mid-360: the real Mid360 module's lidar and imu streams, read from the simulated world by the native sim2_lidar (./rust), which poses the world's shapes from its observations and casts each sweep itself."""

from pathlib import Path
from threading import Thread
from typing import Any, ClassVar

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.packages.sim2.protocols.sim import SimSensor, SimSensorConfig
from dimos.robot.assets.model import UsdModel
from dimos.simulation.sensors.airy.pattern import AiryPattern
from dimos.simulation.sensors.lidar import SimLidar
from dimos.simulation.sensors.mid360.lidar import sim_mid360
from dimos.simulation.sensors.mid360.pattern import POINT_RATE, Mid360Pattern
from dimos.spec import perception
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.lfs import pull_model_assets

logger = setup_logger()


class LivoxSimConfig(NativeModuleConfig, SimSensorConfig):
    source_dir: str | None = "dimos/packages/sim2/modules/livox/rust"
    executable: str = "result/bin/sim2_lidar"
    build_command: str | None = "nix build -L -f ../../../../../../native/rust dimos-sim2-livox"
    stdin_config: bool = True
    usd: UsdModel = Field(
        default_factory=lambda: UsdModel.from_file(Path(__file__).parent / "assets" / "mid360.usda")
    )
    rate_hz: float = 10.0
    imu_rate_hz: float = 200.0
    # stamp_tolerance for its IMU; None is one IMU sample period.
    imu_stamp_tolerance: float | None = None
    geom_groups: tuple[int, ...] = (0, 3)
    # Every keep_every-th point of the pattern is cast, for a consumer that would thin the cloud as much anyway.
    keep_every: int = 1
    # False: no returns off the robot it rides, as a SLAM module's body mask leaves its clouds.
    sees_own_robot: bool = True
    seed: int = 0
    # The link of its USD (under its root link) its IMU samples are in; None: in the lidar's own frame, as an Airy stamps them.
    imu_link: str | None = "imu_link"
    # Points a second, and the lidar the pattern and returns are read from: the Mid-360's, which a lidar like it swaps.
    point_rate: ClassVar[float] = POINT_RATE

    def sim_lidar(self) -> SimLidar:
        """The Python lidar whose pattern, returns, first point and lens the native one fires; it casts nothing."""
        return sim_mid360(CastsNothing(), self.seed)

    def imu_role(self) -> str:
        root = self.usd.root_link
        return root if self.imu_link is None else f"{root}/{self.imu_link}"

    def to_config_dict(self) -> dict[str, Any]:
        """The native lidar's config: the rates and tolerances, and the lidar's pattern tables, return model, first point and lens height, read from its SimLidar."""
        lidar = self.sim_lidar()
        returns = lidar.returns
        return {
            "lidar_role": self.usd.root_link,
            "imu_role": self.imu_role(),
            "rate_hz": self.rate_hz,
            "stamp_tolerance": 1 / self.rate_hz
            if self.stamp_tolerance is None
            else self.stamp_tolerance,
            "imu_rate_hz": self.imu_rate_hz,
            "imu_stamp_tolerance": 1 / self.imu_rate_hz
            if self.imu_stamp_tolerance is None
            else self.imu_stamp_tolerance,
            "geom_groups": list(self.geom_groups),
            "keep_every": self.keep_every,
            "sees_own_robot": self.sees_own_robot,
            "points_per_scan": int(self.point_rate / self.rate_hz),
            "pattern": _pattern(lidar.pattern),
            "returns": {
                "blind_range": returns.blind_range,
                "max_range": returns.max_range,
                "noise_floor_m": returns.noise_floor_m,
                "noise_per_m": returns.noise_per_m,
                "incidence_exponent": returns.incidence_exponent,
                "incidence_deg": list(returns.incidence_deg),
                "incidence_p_return": list(returns.incidence_p_return),
            },
            "seed": lidar.seed,
            "first_point": lidar._k,
            "lens_height": lidar.lens_height,
        }


class CastsNothing:
    """The raycaster of a Python lidar only read for its tables: the native one casts."""

    def cast(
        self, origin: NDArray[np.float64], directions: NDArray[np.float64], max_range: float
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        raise RuntimeError("a native lidar's Python lidar casts nothing")


def _pattern(pattern: object) -> dict[str, Any]:
    """A pattern's tables, as the native lidar fires them."""
    if isinstance(pattern, AiryPattern):
        from dimos.simulation.sensors.airy import pattern as airy

        return {
            "spinning": {
                "elevation": [float(x) for x in airy._ELEVATION],
                "azimuth_offset": [float(x) for x in airy._AZIMUTH_OFFSET],
                "azimuth_steps": airy.AZIMUTH_STEPS,
            }
        }
    if isinstance(pattern, Mid360Pattern):
        from dimos.simulation.sensors.mid360 import pattern as mid360

        return {
            "harmonic": {
                "point_rate": mid360.POINT_RATE,
                "channels": mid360.CHANNELS,
                "freq_fast": pattern.freq_fast,
                "order_fast": pattern.order_fast,
                "freq_slow": pattern.freq_slow,
                "order_slow": pattern.order_slow,
                "m_idx": [int(m) for m in pattern._m_idx],
                "q_idx": [int(q) for q in pattern._q_idx],
                "folded": [[[c.real, c.imag] for c in term] for term in pattern._folded],
            }
        }
    raise TypeError(f"no native lidar fires a {type(pattern).__name__}")


class LivoxSim(NativeModule, SimSensor, perception.Lidar, perception.IMU):
    """A Mid-360 on its mount, sending what the real Mid360 module sends: a cloud each scan and its IMU, each stamped with the world time it read."""

    config: LivoxSimConfig
    lidar: Out[PointCloud2]
    imu: Out[Imu]

    @native_rpc
    def load_world(
        self, snapshot: dict[str, Any], imu_entity: str, imu_on_body: list[float]
    ) -> None: ...

    @property
    def imu_frame_id(self) -> str:
        return self.tf_frames[self.config.imu_role()]

    @rpc
    def build(self) -> None:
        # Before its process (launched here, as it serves rpcs) serves its files, which name every mesh layer its USD references.
        pull_model_assets(self.config.usd)
        super().build()
        # The world answers once it is built, after every module started: asked off the caller's thread.
        Thread(target=self._join_world, name=f"{self.frame_id} world", daemon=True).start()

    def _join_world(self) -> None:
        """Hand the process what it cannot ask the world itself: everything said before it listened, and which body its IMU rides."""
        if not self.wait_for_world():
            return
        try:
            snapshot = self.world.snapshot()
            entity, on_body = self.world.frame_on_body(self.imu_frame_id)
            self.load_world(snapshot, entity, on_body)
        except Exception:
            logger.exception(f"{self.frame_id}: the world never answered, so it reads nothing")
