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

"""Smoke test of an installed dimos-visualization.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
No viewer opens: the bridge records what it would show.
"""

from pathlib import Path
import socket
import subprocess
import sys
import time

import numpy as np
from rerun.experimental import RrdReader

from dimos.constants import RECORDINGS_DIR
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.visualization.rerun.bridge import RerunBridgeModule


class Sensors(Module):
    color_image: Out[Image]
    lidar: Out[PointCloud2]

    @rpc
    def publish(self) -> None:
        self.color_image.publish(Image.from_numpy(np.full((48, 64, 3), 128, np.uint8)))
        self.lidar.publish(PointCloud2.from_numpy(np.eye(3, dtype=np.float32), frame_id="world"))


def free_port() -> int:
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        return int(server.getsockname()[1])


if __name__ == "__main__":
    command = Path(sys.executable).with_name("rerun-bridge")
    shown = subprocess.run([command, "--help"], check=True, stdout=subprocess.PIPE, text=True)
    assert "--rerunbridgemodule.host" in shown.stdout

    bridge = RerunBridgeModule.blueprint(
        # Not the default port: a dimos on this machine may serve a viewer there.
        connect_url=f"rerun+http://127.0.0.1:{free_port()}/proxy",
        rerun_open="none",
        rerun_save=True,
    )
    coordinator = ModuleCoordinator.build(autoconnect(Sensors.blueprint(), bridge))
    try:
        sensors = coordinator.get_instance(Sensors)
        for _ in range(30):
            sensors.publish()
            time.sleep(0.1)
    finally:
        coordinator.stop()

    (recording,) = RECORDINGS_DIR.glob("*/rerun.rrd")
    entities = set(RrdReader(recording).stream().collect().schema().entity_paths())
    print(sorted(entities))
    assert {"/world/color_image", "/world/lidar"} <= entities
