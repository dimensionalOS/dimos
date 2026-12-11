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

"""A Go2 recording replayed with the ports GO2Connection would publish live."""

from __future__ import annotations

from collections.abc import Callable, Generator
from threading import Lock
import time
from typing import Any, ClassVar

from pydantic import Field, model_validator
from reactivex import interval
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.memory.replay_module import ReplayModule, ReplayModuleConfig
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.unitree.go2.connection import ConnectionConfig, GO2Connection
from dimos.utils.generic import classproperty


class Go2ReplayConfig(ConnectionConfig, ReplayModuleConfig):
    # GO2Connection's settings, so its blueprint arguments and CLI flags still apply.
    dataset: str = Field(default_factory=lambda m: m["g"].replay_db)

    @model_validator(mode="after")
    def _go2_replay_flags(self) -> Go2ReplayConfig:
        self.loop = self.loop or self.replay_loop
        self.exit_on_end = self.exit_on_end or self.replay_exit
        return self


class Go2Replay(ReplayModule):
    """A Go2 recording as GO2Connection's ports; an older recording's odom poses become odometry."""

    config: Go2ReplayConfig
    lidar: Out[PointCloud2]
    color_image: Out[Image]
    odometry: Out[Odometry]
    joint_state: Out[JointState]
    camera_info: Out[CameraInfo]
    tf: Out[TFMessage]
    cmd_vel: In[Twist]
    velocity_command: In[JointState]

    @classproperty
    def name(cls) -> str:  # noqa: N805
        # GO2Connection's name: its remaps and --go2connection.* flags apply to this.
        return GO2Connection.name  # type: ignore[no-any-return]

    # GO2Connection's methods; `Any` self since they only touch ports and config this class shares.
    _odometry_from_pose: ClassVar[Callable[[Any, PoseStamped], tuple[Odometry, bool] | None]] = (
        GO2Connection._odometry_from_pose
    )
    _publish_from_odometry: ClassVar[Callable[[Any, Odometry], None]] = (
        GO2Connection._publish_from_odometry
    )
    _odom_to_tf = GO2Connection._odom_to_tf

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._odom_lock = Lock()
        self._previous_odom: PoseStamped | None = None

    def _stream_name(self, port: str, available: set[str]) -> str | None:
        if port == "odometry":
            names = ("go2_odometry", "odometry", "go2_odom", "odom")
            return next((n for n in names if n in available), port)
        if port not in ("lidar", "color_image"):
            return None  # derived here, not replayed
        recorded = f"go2_{port}"
        return recorded if recorded in available else port

    def _start(self) -> None:
        super()._start()
        # GO2Connection's own method: this class has the ports and config it uses.
        self.register_disposable(Disposable(self.odometry.subscribe(self._publish_from_odometry)))
        if self.config.camera:
            info = GO2Connection.camera_info_static
            self.register_disposable(
                interval(1.0).subscribe(
                    lambda _: self.camera_info.publish(info.with_ts(time.time()))
                )
            )

    def _rows_of(self, name: str) -> Generator[tuple[float, str, Any], None, None]:
        """*name*'s rows, with an older recording's odom poses read as odometry."""
        for ts, row_name, obs in super()._rows_of(name):
            if isinstance(obs, Observation) and issubclass(obs.data_type, PoseStamped):
                try:
                    pose = obs.data
                except Exception:
                    yield ts, row_name, obs  # the reader reports the failed read
                    continue
                # GO2Connection's own method, on the reader thread so poses convert in order.
                measured = self._odometry_from_pose(pose)
                if measured is None:
                    continue  # an invalid pose is dropped, as live
                obs = obs.derive(data=measured[0])
            yield ts, row_name, obs

    @rpc
    def publish_request(self, topic: str, data: dict[str, Any]) -> dict[str, Any]:
        """A recording takes no requests."""
        return {"status": "ok", "message": "replay"}

    @rpc
    def battery_soc(self) -> int | None:
        return None
