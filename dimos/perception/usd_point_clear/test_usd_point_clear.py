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

import contextlib
from pathlib import Path
import queue
import time

import numpy as np
import pytest

from dimos.core import native_module
from dimos.core.transport import LCMTransport
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.usd_point_clear.module import UsdPointClear

# A 0.4 m box on the robot's body frame.
_ROBOT_USDA = """#usda 1.0
(
    defaultPrim = "robot"
)

def Xform "robot"
{
    def Xform "body"
    {
        def Cube "box"
        {
            double size = 0.4
        }
    }
}
"""


def _tf(x: float, ts: float) -> TFMessage:
    """The body `x` m ahead of the lidar at stamp `ts`."""
    return TFMessage(
        Transform(Vector3(x, 0.0, 0.0), frame_id="lidar", child_frame_id="robot/body", ts=ts)
    )


def _cloud(xs: list[float], ts: float) -> PointCloud2:
    points = np.array([[x, 0.0, 0.0] for x in xs], dtype=np.float32)
    return PointCloud2.from_numpy(points, frame_id="lidar", timestamp=ts)


def _drain(clouds: queue.Queue[PointCloud2]) -> list[PointCloud2]:
    drained = []
    with contextlib.suppress(queue.Empty):
        while True:
            drained.append(clouds.get_nowait())
    return drained


def test_clears_the_body_where_tf_put_it_at_the_clouds_stamp(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setattr(native_module.global_config, "transport", "lcm")
    usd = tmp_path / "robot.usda"
    usd.write_text(_ROBOT_USDA)
    module = UsdPointClear(usd_path=str(usd), padding=0.05)
    names = {
        "raw_cloud": PointCloud2,
        "tf": TFMessage,
        "tf_static": TFMessage,
        "filtered_cloud": PointCloud2,
    }
    transports = {
        name: LCMTransport(f"/usd_point_clear_test/{name}", kind) for name, kind in names.items()
    }
    filtered: queue.Queue[PointCloud2] = queue.Queue()
    try:
        for name, transport in transports.items():
            module.set_transport(name, transport)
        transports["filtered_cloud"].subscribe(filtered.put)
        module.build()
        module.start()
        # The body moves from 1 m to 3 m between stamps 100 and 101; sent until the process is listening.
        deadline = time.monotonic() + 30
        first = []
        while not first and time.monotonic() < deadline:
            transports["tf"].broadcast(None, _tf(1.0, 100.0))
            transports["tf"].broadcast(None, _tf(3.0, 101.0))
            # Stamped 100.5: the body was at 2 m, whatever tf says now.
            transports["raw_cloud"].broadcast(None, _cloud([1.0, 2.0, 3.0, 5.0], 100.5))
            time.sleep(0.5)
            first = _drain(filtered)
        assert first, "no filtered cloud came back"
        for cloud in first:
            assert sorted(cloud.as_numpy()[0][:, 0].round(3)) == [1.0, 3.0, 5.0]
            assert (cloud.frame_id, cloud.ts) == ("lidar", pytest.approx(100.5))

        # Stamped 101.5, ahead of tf: it waits for the sample at 102 and filters at 4 m.
        transports["raw_cloud"].broadcast(None, _cloud([3.0, 4.0, 5.0], 101.5))
        time.sleep(0.2)
        assert filtered.empty()
        transports["tf"].broadcast(None, _tf(5.0, 102.0))
        second = filtered.get(timeout=5)
        assert sorted(second.as_numpy()[0][:, 0].round(3)) == [3.0, 5.0]
    finally:
        module.stop()
        for transport in transports.values():
            transport.stop()
