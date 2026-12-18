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


"""A simulated IMU with no world of its own: a native twin (rust/, sim2_imu) mirrors the body it rides from the world's frames and reads it at its rate."""

from threading import Thread
from typing import Any

from pydantic import model_validator

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig, native_rpc
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.packages.sim2.protocols.sim import SimSensor, SimSensorConfig
from dimos.robot.assets.model import UsdModel
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class SimImuConfig(NativeModuleConfig, SimSensorConfig):
    source_dir: str | None = "dimos/packages/sim2/modules/imu/rust"
    executable: str = "result/bin/sim2_imu"
    build_command: str | None = "nix build -L -f ../../../../../../native/rust dimos-sim2-imu"
    stdin_config: bool = True
    usd: UsdModel = UsdModel.from_layer("""#usda 1.0
(defaultPrim = "sim_imu")
def Xform "sim_imu" {
    def Xform "imu_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
}
""")
    rate_hz: float = 200.0

    @model_validator(mode="after")
    def _one_period_unless_given(self) -> "SimImuConfig":
        # The process takes a number: None is one sample period.
        if self.stamp_tolerance is None:
            self.stamp_tolerance = 1 / self.rate_hz
        return self


class SimImu(NativeModule, SimSensor):
    """Its readings are the world's own state of the body it is fixed on (the robot's root, or the link a joint moves it on), turned into its frame: gyro, accelerometer (gravity's reaction included) and orientation, stamped with the world time read."""

    config: SimImuConfig
    imu: Out[Imu]

    @native_rpc
    def ride(
        self, snapshot: dict[str, Any], entity: str, frame_on_body: list[float], frame_id: str
    ) -> None: ...

    @rpc
    def build(self) -> None:
        # Builds and launches the process, which serves its rpcs and listens to the world from now on.
        super().build()
        Thread(target=self._ride_the_world, name=f"{self.frame_id} mount", daemon=True).start()

    def _ride_the_world(self) -> None:
        """Once the world sends a frame (it is built), tell the process the body it rides and what the world said before it listened."""
        if not self.wait_for_world():
            return
        try:
            entity, frame_on_body = self.world.frame_on_body(self.frame_id)
            self.ride(self.world.snapshot(), entity, frame_on_body, self.frame_id)
        except Exception:
            logger.exception(f"{self.frame_id}: the IMU could not be mounted on the world")


class SimImuAnglesConfig(SimImuConfig):
    # The twin that also writes its orientation as roll, pitch, yaw.
    executable: str = "result/bin/sim2_imu_angles"


class SimImuAngles(SimImu):
    """An IMU that also writes its orientation as the roll, pitch, yaw (deg, extrinsic x, y, z) some real IMUs write."""

    config: SimImuAnglesConfig
    imu_rpy: Out[Vector3]
