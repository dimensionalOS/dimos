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

from threading import Event, Thread
import time
from typing import Any

import numpy as np

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

# As many points as a Go2 scan, so that the LCM transport still has to split the message.
SCAN_POINTS = 28_000


class MockRobotClient(Module):
    """A robot for the tests of core. Ten times a second it publishes a pose and a scan."""

    odometry: Out[PoseStamped]
    lidar: Out[PointCloud2]
    mov: In[Vector3]

    mov_msg_count = 0

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop_event = Event()
        self._thread = None

    def mov_callback(self, msg) -> None:  # type: ignore[no-untyped-def]
        self.mov_msg_count += 1

    @rpc
    def start(self) -> None:
        super().start()

        # The loop builds a scan between poses, and the first one imports open3d.
        # Pay it before the loop publishes anything so the tests' 10 s waits for
        # the next pose never sit behind it.
        PointCloud2.lcm_warmup()

        self._thread = Thread(target=self.odomloop)  # type: ignore[assignment]
        self._thread.start()  # type: ignore[attr-defined]
        self.mov.subscribe(self.mov_callback)

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

        super().stop()

    def odomloop(self) -> None:
        points = np.random.default_rng(0).uniform(-5.0, 5.0, (SCAN_POINTS, 3))
        step = 0
        while not self._stop_event.wait(0.1):
            now = time.time()
            # Each pose differs from the one before it.
            self.odometry.publish(
                PoseStamped(ts=now, frame_id="world", position=[0.1 * step, 0.0, 0.0])
            )
            self.lidar.publish(PointCloud2.from_numpy(points, frame_id="world", timestamp=now))
            step += 1
