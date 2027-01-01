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

"""Open a Go2 DDS mcap directly as a read-only memory store.

    from dimos.robot.unitree.go2.dds.store import Go2McapStore

    store = Go2McapStore(path="569b8401f15745ef68663dc3ac5fba0d/go2_china_office_indoor.mcap")
    print(store.list_streams())
    for obs in store.streams.lidar.limit(5):
        print(obs.ts, obs.data)         # obs.data is a dimos PointCloud2

Thin Go2 wiring over the generic :class:`dimos.memory.store.mcap.McapStore`:
supplies the Go2 codec set and stream-name map, and resolves the path through
the data directory, or a data reference.
"""

from __future__ import annotations

from typing import Any
import warnings

from dimos.memory.store.mcap import McapStore
from dimos.robot.unitree.go2.dds.codec import GO2_CODECS
from dimos.utils.data import resolve_named_path

# memory stream name -> Go2 DDS topic.
STREAMS: dict[str, str] = {
    "lidar": "rt/utlidar/cloud",
    "lidar_deskewed": "rt/utlidar/cloud_deskewed",
    "height_map": "rt/utlidar/height_map_array",
    "imu": "rt/utlidar/imu",
    "odom": "rt/utlidar/robot_odom",
    "color_image": "rt/frontvideo",
    "color_image_h264": "rt/frontvideo/h264",
    "lowstate": "rt/lowstate",
    "lowcmd": "rt/lowcmd",
    "sportmodestate": "rt/sportmodestate",
}


class Go2McapStore(McapStore):
    """``McapStore`` preset with the Go2 codecs, stream names, and path resolution."""

    def __init__(self, *, path: str, **kwargs: Any) -> None:
        warnings.warn(
            "Go2McapStore is deprecated; use dimos.memory.cli.dataset.open_dataset "
            "for native and legacy Go2 MCAP recordings. Legacy DDS codecs remain supported.",
            DeprecationWarning,
            stacklevel=2,
        )
        super().__init__(
            path=str(resolve_named_path(path, ".mcap")),
            codecs=GO2_CODECS,
            streams=STREAMS,
            **kwargs,
        )
