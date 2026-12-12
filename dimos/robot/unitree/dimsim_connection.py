# Copyright 2025-2026 Dimensional Inc.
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

from contextlib import ExitStack
import threading
from typing import Any
import uuid

from reactivex import Observable, Subject

from dimos.core.transport import PubSubTransport, ZenohTransport
from dimos.core.transport_factory import zenoh_prefix
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.unitree.motion_timer import MotionTimer
from dimos.simulation.dimsim.config import DimSimConfig
from dimos.simulation.dimsim.dimsim_process import DimSimProcess
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_WIDTH = 640
_HEIGHT = 288
_FOV_DEG = 46


class DimSimConnection:
    """DimSim on zenoh keys of its own; GO2Connection publishes what it sends as its outputs."""

    camera_info_static: CameraInfo = CameraInfo.from_fov(
        fov_deg=_FOV_DEG,
        width=_WIDTH,
        height=_HEIGHT,
        axis="horizontal",
        frame_id="camera_optical",
    )

    def __init__(self, config: DimSimConfig) -> None:
        self.config = config
        # Keys of its own per simulator keep its topics off the public ones and off other simulators'.
        self.zenoh_key = f"{zenoh_prefix()}dimsim/{uuid.uuid4().hex}"
        self._dimsim_process = DimSimProcess(config, zenoh_key=self.zenoh_key)
        self._cmd_transport: PubSubTransport[Twist] = ZenohTransport(
            f"{self.zenoh_key}/cmd_vel", Twist
        )
        self._odom: Subject[PoseStamped] = Subject()
        self._video: Subject[Image] = Subject()
        self._lidar: Subject[PointCloud2] = Subject()
        self._lowstate: Subject[Any] = Subject()
        self._inputs: list[tuple[PubSubTransport[Any], Subject[Any]]] = [
            (ZenohTransport(f"{self.zenoh_key}/odom", PoseStamped), self._odom),
            (ZenohTransport(f"{self.zenoh_key}/color_image", Image), self._video),
            (ZenohTransport(f"{self.zenoh_key}/lidar", PointCloud2), self._lidar),
        ]
        # Set by the first odom, or by stop() to end a start waiting for it.
        self._first_odom = threading.Event()
        # Set by stop() to cut a start short.
        self._stopping = threading.Event()
        self._resources: ExitStack | None = None
        self._lifecycle_lock = threading.Lock()
        # Held by stop() while it shuts things down; start() waits for it.
        self._stop_lock = threading.Lock()
        self._motion_timer = MotionTimer()
        self._command_ready = False

    def start(self) -> None:
        with self._lifecycle_lock:
            # A stop still shutting down would take the new simulator down with it.
            with self._stop_lock:
                pass
            if self._resources is not None:
                return
            self._first_odom.clear()
            self._stopping.clear()
            with ExitStack() as resources:
                resources.callback(self._cmd_transport.stop)
                self._cmd_transport.start()
                # Subscribe before the sim comes up so its first odom can't be missed.
                for transport, subject in self._inputs:
                    resources.callback(transport.stop)
                    transport.start()
                    resources.callback(transport.subscribe(subject.on_next))
                first = self._odom.subscribe(lambda _: self._first_odom.set())
                resources.callback(first.dispose)
                # Stop the producer before detaching subscribers or closing zenoh.
                resources.callback(self._dimsim_process.stop)
                try:
                    self._dimsim_process.start(self._stopping)
                    got_odom = not self.config.headless or self._first_odom.wait(
                        self.config.first_odom_timeout
                    )
                except Exception:
                    # A start that stop() killed may fail; that is the stop.
                    if self._stopping.is_set():
                        return
                    raise
                # Under the lock stop() takes, so a stop lands before or after, not between.
                with self._motion_timer.command():
                    if self._stopping.is_set():
                        # stop() came during the start: leaving the block closes it all.
                        return
                    if not got_odom:
                        raise TimeoutError(
                            f"DimSim reported ready but no /odom arrived within "
                            f"{self.config.first_odom_timeout:.0f} s on {self.zenoh_key}/odom."
                        )
                    self._resources = resources.pop_all()
                    self._command_ready = True

    def stop(self) -> None:
        """Return at once, without waiting for a start in progress.

        That start, installing, launching or waiting, sees the stop and closes what
        it opened; a running simulator is stopped here.
        """
        with self._stop_lock:
            with self._motion_timer.command() as timeout:
                timeout.cancel()
                self._command_ready = False
                self._stopping.set()
                self._first_odom.set()
                resources, self._resources = self._resources, None
            self._dimsim_process.stop()
            if resources is not None:
                resources.close()

    def lidar_stream(self) -> Observable[PointCloud2]:
        return self._lidar

    def odom_stream(self) -> Observable[PoseStamped]:
        return self._odom

    def video_stream(self) -> Observable[Image]:
        return self._video

    def lowstate_stream(self) -> Observable[Any]:
        return self._lowstate

    def move(self, twist: Twist, duration: float = 0.0) -> bool:
        with self._motion_timer.command() as timeout:
            if not self._command_ready:
                return False
            self._cmd_transport.publish(twist)
            if duration <= 0:
                timeout.cancel()
                return True
            timer = timeout.arm(duration, lambda: self._cmd_transport.publish(Twist()))

        # DimSim drops the velocity after 500 ms without a fresh command.
        while not timer.finished.wait(0.1):
            with self._motion_timer.command() as timeout:
                if not timeout.is_current(timer):
                    break
                self._cmd_transport.publish(twist)
        return True

    def standup(self) -> bool:
        return True

    def liedown(self) -> bool:
        return True

    def balance_stand(self) -> bool:
        return True

    def sport_command(self, api_id: int) -> bool:
        return True

    def stop_movement(self) -> None:
        self.move(Twist())

    def set_obstacle_avoidance(self, enabled: bool = True) -> bool:
        return True

    def set_rage_mode(self, enable: bool) -> bool:
        return True

    def set_light(self, level: int) -> bool:
        return True

    def switch_joystick(self, enable: bool = True) -> bool:
        return True

    def publish_request(self, topic: str, data: dict[str, Any]) -> dict[Any, Any]:
        return {}
