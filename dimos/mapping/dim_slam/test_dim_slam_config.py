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

"""DimSlamConfig refuses fields it does not have, so an old or misspelled setting fails loudly."""

from types import SimpleNamespace
from typing import get_type_hints

from pydantic import ValidationError
import pytest

from dimos.core.stream import In, Out
from dimos.mapping.dim_slam.dim_slam import (
    DimSlam,
    DimSlamConfig,
    ImuConfig,
    LidarConfig,
    MapConfig,
    SourceConfig,
)
from dimos.msgs.files.File import File
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String


@pytest.mark.parametrize(
    ("field", "hint"),
    [("publish_rate", "publish_every"), ("replay_buffer_seconds", "carried forward")],
)
def test_a_removed_field_names_what_replaced_it(field: str, hint: str) -> None:
    with pytest.raises(ValidationError, match=f"{field} was removed in dimSLAM v1.0.*{hint}"):
        DimSlamConfig(camera_mode="stereo", **{field: 1.0})


def test_an_unknown_top_level_field_is_refused() -> None:
    with pytest.raises(ValidationError, match="publish_hz"):
        DimSlamConfig(camera_mode="stereo", publish_hz=10.0)


@pytest.mark.parametrize(
    "build",
    [
        lambda: ImuConfig(frame_id="imu", gyro_noise=0.1),
        lambda: LidarConfig(frame_id="lidar", voxel=0.1),
        lambda: SourceConfig(parent_frame_id="a", child_frame_id="b", variance=1.0),
        lambda: MapConfig(size=1.0),
        lambda: DimSlamConfig(lidars=[{"frame_id": "lidar", "keep_every": 3, "bogus": 1}]),
    ],
)
def test_an_unknown_nested_field_is_refused(build) -> None:
    with pytest.raises(ValidationError, match="Extra inputs are not permitted"):
        build()


def test_a_valid_config_still_builds() -> None:
    config = DimSlamConfig(
        lidars=[LidarConfig(frame_id="front_lidar")],
        imus=[ImuConfig(frame_id="front_lidar", gyro_variance=1e-6)],
        publish_every=4,
    )
    assert config.to_config_dict()["camera_mode"] == ""


def test_body_mask_needs_deskew() -> None:
    with pytest.raises(ValidationError, match="needs deskew.enabled"):
        DimSlamConfig(body_mask={"enabled": True})


def test_body_mask_reaches_the_module_as_the_fetched_usd() -> None:
    config = DimSlamConfig(
        deskew={"enabled": True, "frame": "lidar"},
        body_mask={"enabled": True, "padding_m": 0.1, "links": ["leg"], "keep_s": 2.0},
    )
    config._usd_text = "#usda 1.0"
    wire = config.to_config_dict()
    assert wire["deskew"]["frame"] == "lidar"
    assert wire["body_mask"] == {
        "usd": "#usda 1.0",
        "padding_m": 0.1,
        "links": ["leg"],
        "keep_s": 2.0,
    }
    # off: no USD reaches the module, so nothing is cut
    assert DimSlamConfig().to_config_dict()["body_mask"]["usd"] == ""


def test_the_module_takes_joint_states_and_asks_for_its_usd() -> None:
    hints = get_type_hints(DimSlam)
    assert hints["joint_state"] == In[JointState]
    assert hints["hardware_file_request"] == Out[String]
    assert hints["hardware_file_response"] == In[File]


class _Port:
    def __init__(self) -> None:
        self.subscribers: list = []
        self.sent: list = []

    def subscribe(self, callback):
        self.subscribers.append(callback)
        return lambda: self.subscribers.remove(callback)

    def publish(self, msg) -> None:
        self.sent.append(msg)


def test_the_usd_is_asked_for_until_it_answers() -> None:
    hardware_file_response, hardware_file_request = _Port(), _Port()

    def answer(msg: String) -> None:
        hardware_file_request.sent.append(msg)
        # the first request is lost (the hardware module not up yet); the second is answered, after another file
        if len(hardware_file_request.sent) == 2:
            for callback in list(hardware_file_response.subscribers):
                callback(File("meshes/base_link.usdc", b"mesh"))
                callback(File("hardware.usda", b"#usda 1.0"))

    hardware_file_request.publish = answer
    module = SimpleNamespace(
        config=DimSlamConfig(deskew={"enabled": True}, body_mask={"enabled": True}),
        hardware_file_response=hardware_file_response,
        hardware_file_request=hardware_file_request,
    )
    assert DimSlam._fetch_usd(module) == "#usda 1.0"
    assert [msg.data for msg in hardware_file_request.sent] == ["hardware.usda", "hardware.usda"]
    assert hardware_file_response.subscribers == []


def test_no_usd_fails_start_rather_than_running_uncut() -> None:
    module = SimpleNamespace(
        config=DimSlamConfig(
            deskew={"enabled": True}, body_mask={"enabled": True, "usd_timeout_s": 1.0}
        ),
        hardware_file_response=_Port(),
        hardware_file_request=_Port(),
    )
    with pytest.raises(RuntimeError, match="no answer to 'hardware.usda'"):
        DimSlam._fetch_usd(module)
