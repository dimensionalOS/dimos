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

import subprocess
from types import SimpleNamespace

import numpy as np
from pytest_mock import MockerFixture

from dimos.memory.cli.render import (
    _frame_first_seen,
    _open_viewer,
    _pair_camera_infos,
)
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


def test_open_viewer_detaches_from_terminal(mocker: MockerFixture) -> None:
    mocker.patch("dimos.memory.cli.render.find_executable", return_value="/venv/bin/rerun")
    launch = mocker.patch.object(subprocess, "Popen")

    _open_viewer("recording with spaces.rrd")

    launch.assert_called_once_with(
        ["/venv/bin/rerun", "recording with spaces.rrd"],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


def _entry(name: str, data: object) -> tuple:  # type: ignore[type-arg]
    return (name, SimpleNamespace(), SimpleNamespace(data=data))


def _info(frame_id: str) -> CameraInfo:
    return CameraInfo.from_intrinsics(
        fx=500.0, fy=500.0, cx=320.0, cy=240.0, width=640, height=480, frame_id=frame_id
    )


def _image(frame_id: str) -> Image:
    return Image(data=np.zeros((4, 4, 3), dtype=np.uint8), frame_id=frame_id)


def test_pairs_by_frame_id() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("camera_optical")),
        _entry("lidar", SimpleNamespace()),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image"}
    info, frame = pinholes["color_image"]
    assert info.frame_id == "camera_optical"
    assert frame == "camera_optical"
    assert paired == {"camera_info"}


def test_falls_back_to_single_pair_on_frame_mismatch() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("other_frame")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image"}
    _, frame = pinholes["color_image"]
    assert frame == "other_frame"
    assert paired == {"camera_info"}


def test_unmatched_info_stays_unpaired() -> None:
    renderable = [
        _entry("front_info", _info("front_optical")),
        _entry("rear_info", _info("rear_optical")),
        _entry("front_image", _image("front_optical")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"front_image"}
    assert paired == {"front_info"}


def test_one_info_many_images_matches_all_same_frame() -> None:
    renderable = [
        _entry("camera_info", _info("camera_optical")),
        _entry("color_image", _image("camera_optical")),
        _entry("depth_image", _image("camera_optical")),
    ]
    pinholes, paired = _pair_camera_infos(renderable)
    assert set(pinholes) == {"color_image", "depth_image"}
    assert paired == {"camera_info"}


def test_no_infos() -> None:
    renderable = [_entry("color_image", _image("camera_optical"))]
    pinholes, paired = _pair_camera_infos(renderable)
    assert pinholes == {}
    assert paired == set()


def _tf(child: str, ts: float) -> TFMessage:
    return TFMessage(
        Transform(
            translation=Vector3(1.0, 0.0, 0.0),
            rotation=Quaternion(0.0, 0.0, 0.0, 1.0),
            frame_id="world",
            child_frame_id=child,
            ts=ts,
        )
    )


def test_frame_first_seen_takes_first_ts_per_frame() -> None:
    with MemoryStore() as store:
        tf = store.stream("tf", TFMessage)
        tf.append(_tf("a", 5.0), ts=5.0)
        tf.append(_tf("b", 6.0), ts=6.0)
        tf.append(_tf("a", 7.0), ts=7.0)
        seen = _frame_first_seen([("tf", tf, tf.first())], {"a", "b"})
    assert seen == {"a": 5.0, "b": 6.0}
