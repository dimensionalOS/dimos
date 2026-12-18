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

from collections.abc import Iterator
from dataclasses import replace
from hashlib import sha256
import os
from pathlib import Path
from queue import Queue
from typing import Any
from unittest.mock import Mock

import numpy as np
import onnxruntime as ort
import pytest
from pytest_mock import MockerFixture

from dimos.control._control_test_helpers import LocalTransport
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.fiducial.registration import CameraIntrinsics, Registration
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing_sensors import PickupCameraInfo
from dimos.robot.unitree.g1.pickup_policy import PickupCommand, PickupRequest, PickupResponse
from dimos.robot.unitree.g1.pickup_worker import PickupWorker
from dimos.utils.testing.waiting import wait_until


class _MemoryRPC(LCMRPC):
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(url="memq://", **kwargs)


@pytest.fixture
def model(mocker: MockerFixture) -> Mock:
    session: Mock = mocker.patch.object(ort, "InferenceSession").return_value
    session.run.return_value = [np.array([[1.0, -0.5, -0.4, 0.75]])]
    return session


@pytest.fixture
def mount() -> Registration:
    return Registration(
        frame_id="torso_link",
        optical_frame="camera_optical",
        origin_m=(0.154, 0, 0),
        rotation_xyzw=(0, 0, 0, 1),
        depth_bias_m=0,
    )


@pytest.fixture
def worker(tmp_path: Path, model: Mock) -> Iterator[PickupWorker]:
    path = tmp_path / "pickup.onnx"
    path.write_bytes(b"test")
    module = PickupWorker(pickup_onnx=path, rpc_transport=_MemoryRPC)
    try:
        for port in ("depth_image", "pickup_camera", "pickup_request", "pickup_response"):
            module.set_transport(port, LocalTransport())
        module.start()
        yield module
    finally:
        module.stop()


def test_metric_depth_and_hand_feedback_drive_one_decision_per_stride(
    worker: PickupWorker, model: Mock, mount: Registration
) -> None:
    assert worker.pickup_enabled()
    replies: Queue[PickupResponse] = Queue()
    worker.pickup_response.subscribe(replies.put)
    poses = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    ref = SparseReference("five_point", poses.positions[None], poses.orientations[None])
    pick = PickupRequest("first", 0.3, 0.9, 1.8, 0.1, True, poses, ref, 0.8)
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[240, 320] = 0.89

    def frame(ts: float) -> None:
        count = worker.pickup_status()["pickup_depth_frames"]
        lens = CameraIntrinsics(width=640, height=480, fx=415.69, fy=415.69, cx=320, cy=240)
        worker.pickup_camera.transport.publish(PickupCameraInfo(ts, lens, mount, poses))
        worker.depth_image.transport.publish(
            Image(data=depth, ts=ts, frame_id=mount.optical_frame, format=ImageFormat.DEPTH)
        )
        wait_until(
            lambda: worker.pickup_status()["pickup_depth_frames"] > count, timeout=2, interval=0.005
        )

    def send(request: PickupRequest) -> None:
        count = worker.pickup_status()["pickup_requests"]
        worker.pickup_request.transport.publish(request)
        wait_until(
            lambda: worker.pickup_status()["pickup_requests"] > count, timeout=2, interval=0.005
        )

    send(pick)  # No frame yet.
    frame(1.0)
    send(pick)
    first = replies.get(timeout=2)
    assert first == PickupResponse("first", 1, (0.01, -0.005), -0.4, 0.75)
    inputs = model.run.call_args.args[1]
    assert inputs["depth"].max() == pytest.approx(0.5)
    np.testing.assert_allclose(inputs["grasp"], [[0.3, 0.9, 1.8, 0.1, 1]])
    send(pick)  # Same frame.
    frame(1.1)
    send(pick)  # Half a stride.
    frame(1.2)
    send(replace(pick, shaft=4.5))
    assert replies.get(timeout=2) == replace(first, decision=2)
    inputs = model.run.call_args.args[1]
    np.testing.assert_allclose(inputs["history"][0, :, -2:], [[0.0, 0.0], [1.0, -0.5]])
    np.testing.assert_allclose(inputs["grasp"][0, 2], 1.8)

    frame(1.4)
    send(replace(pick, execution_id="second", shaft=4.5))
    assert replies.get(timeout=2) == replace(first, execution_id="second")
    inputs = model.run.call_args.args[1]
    np.testing.assert_array_equal(inputs["history"][0, :, -2:], np.zeros((2, 2)))
    np.testing.assert_allclose(inputs["grasp"][0, 2], 4.5)
    assert model.run.call_count == 3
    assert worker.pickup_status() == {
        "pid": os.getpid(),
        "execution_id": "second",
        "pickup_sha256": sha256(b"test").hexdigest(),
        "pickup_depth_frames": 4,
        "depth_stamp": 1.4,
        "pickup_requests": 6,
        "pickup_decisions": 3,
        "decision": 1,
    }


def test_command_smoothing_advances_on_control_ticks_between_decisions() -> None:
    command = PickupCommand()
    command.apply(PickupResponse("pick", 1, (0.01, -0.005), -0.4, 0.75))
    np.testing.assert_array_equal(command.offset, np.zeros(3))
    command.smooth()
    command.smooth()
    np.testing.assert_allclose(command.offset, [0.0036, -0.0018, 0])
    assert command.rate == -0.4
    assert command.opening == 0.75


def test_no_model_subscribes_to_neither_camera_nor_requests(model: Mock) -> None:
    worker = PickupWorker(rpc_transport=_MemoryRPC)
    try:
        # No transports wired, because this blueprint does not use a model.
        worker.start()
        assert not worker.pickup_enabled()
        assert worker.pickup_status()["pickup_sha256"] is None
        model.run.assert_not_called()
    finally:
        worker.stop()


def test_live_depth_matches_exposure_pose_in_millimetres(
    worker: PickupWorker, model: Mock, mount: Registration
) -> None:
    lens = CameraIntrinsics(
        width=848, height=480, fx=607.1734, fy=607.1395, cx=431.1035, cy=242.5128
    )
    mount = mount.model_copy(
        update={"optical_frame": "camera_color_optical_frame", "depth_bias_m": 0.002}
    )
    poses = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    goal = SparseReference("five_point", poses.positions[None], poses.orientations[None])
    moved = KeypointPoses(poses.positions.copy(), poses.orientations.copy())
    moved.positions[4, 0] = 0.22
    pick = PickupRequest("real", 0.4, 0.9, 1.8, 0.1, False, moved, goal, 0.8)
    replies: Queue[PickupResponse] = Queue()
    worker.pickup_response.subscribe(replies.put)
    depth = np.zeros((480, 848), dtype=np.uint16)
    depth[243, 431] = 892
    worker.depth_image.transport.publish(
        Image.from_numpy(depth, ImageFormat.DEPTH16, mount.optical_frame, 1.25)
    )
    worker.pickup_camera.transport.publish(PickupCameraInfo(1.2, lens, mount, poses))
    worker.pickup_request.transport.publish(pick)
    wait_until(lambda: worker.pickup_status()["pickup_requests"] == 1, timeout=2)
    assert worker.pickup_status()["pickup_depth_frames"] == 0
    worker.pickup_camera.transport.publish(PickupCameraInfo(1.25, lens, mount, poses))
    wait_until(lambda: worker.pickup_status()["pickup_depth_frames"] == 1, timeout=2)
    worker.pickup_request.transport.publish(pick)
    assert replies.get(timeout=2).execution_id == "real"
    inputs = model.run.call_args.args[1]
    assert inputs["depth"].max() == pytest.approx(0.5)
    assert np.count_nonzero(inputs["depth"]) == 1
    assert inputs["history"][0, 1, 0] == pytest.approx(0.0)
    assert worker.pickup_status()["depth_stamp"] == 1.25
    assert depth[243, 431] == 892
