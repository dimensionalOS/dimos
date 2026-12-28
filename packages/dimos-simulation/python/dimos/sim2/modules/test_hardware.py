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

import asyncio
from typing import Any

import numpy as np

from dimos.core.stream import Stream, Transport
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.state import BODY_WIDTH


class TfStream(Transport[TFMessage]):
    def __init__(self) -> None:
        self.sent: list[TFMessage] = []
        self.subscribers = 0

    def broadcast(self, selfstream: Stream[TFMessage] | None, value: TFMessage) -> None:
        self.sent.append(value)

    def subscribe(self, callback: Any, selfstream: Any = None) -> Any:
        self.subscribers += 1
        return lambda: None

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass


def test_a_device_publishes_its_edges_without_reading_the_tf_stream():
    device = SimCameraModule(sensor=CameraConfig("camera_link", depth=False))
    stream = TfStream()
    device.tf._transport = stream
    try:
        bodies = sorted({name for edge in device.tf_edge_ids for name in edge})
        rows = np.zeros((len(bodies), BODY_WIDTH))
        rows[:, 6] = 1
        rows[:, 2] = np.arange(len(bodies))
        sample = WorldState(
            header=SampleHeader(
                clock_id="test", epoch=0, time_ns=0, source_id="test", frame_id="world"
            ),
            model_revision="test",
            body_ids_length=len(bodies),
            body_ids=bodies,
            body_values_length=rows.size,
            body_values=rows.ravel().tolist(),
            joint_truth=JointState(),
        )
        asyncio.run(device.handle_observations(sample))
        published = {(t.frame_id, t.child_frame_id) for m in stream.sent for t in m.transforms}
        assert published == set(device.tf_edge_ids)
        # A device that only publishes never subscribes to (and decodes) the system's whole tf stream.
        assert stream.subscribers == 0
    finally:
        device.stop()
