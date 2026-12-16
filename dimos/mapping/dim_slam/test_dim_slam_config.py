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

from typing import get_type_hints

from pydantic import ValidationError
import pytest

from dimos.core.stream import In
from dimos.mapping.dim_slam.dim_slam import (
    Covariance,
    DimSlam,
    DimSlamConfig,
    ImuConfig,
    LidarConfig,
    MapConfig,
    SourceConfig,
)
from dimos.msgs.sensor_msgs.JointState import JointState


@pytest.mark.parametrize(
    ("field", "hint"),
    [("publish_rate", "publish_freq_sec"), ("replay_buffer_seconds", "carried forward")],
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


def test_body_mask_reaches_the_module_with_where_to_fetch_the_usds() -> None:
    config = DimSlamConfig(
        deskew={"enabled": True, "frame": "lidar"},
        body_mask={
            "enabled": True,
            "mode": "label",
            "padding_m": 0.1,
            "links": ["leg"],
            "keep_s": 2.0,
        },
    )
    session = {"mode": "client", "connect": ["tcp/127.0.0.1:7447"]}
    config._body_mask_fetch = {"session": session, "key_prefix": "dimos/", "namespace": "alfred"}
    wire = config.to_config_dict()
    assert wire["deskew"]["frame"] == "lidar"
    assert wire["body_mask"] == {
        "enabled": True,
        "mode": "label",
        "session": session,
        "key_prefix": "dimos/",
        "namespace": "alfred",
        "padding_m": 0.1,
        "links": ["leg"],
        "keep_s": 2.0,
        "root_frame": "",
    }
    # off by default, filtering when on
    assert DimSlamConfig().to_config_dict()["body_mask"]["enabled"] is False
    assert DimSlamConfig().to_config_dict()["body_mask"]["mode"] == "filter"


def test_body_mask_mode_is_filter_or_label() -> None:
    with pytest.raises(ValidationError):
        DimSlamConfig(deskew={"enabled": True}, body_mask={"enabled": True, "mode": "cut"})


def test_the_module_takes_joint_states_and_fetches_no_usd_itself() -> None:
    hints = get_type_hints(DimSlam)
    assert hints["joint_state"] == In[JointState]
    assert "hardware_file_request" not in hints
    assert "hardware_file_response" not in hints


def test_publish_pacing_is_one_of_frame_or_period() -> None:
    assert DimSlamConfig(publish_with="rear_lidar").to_config_dict()["publish_with"] == "rear_lidar"
    assert DimSlamConfig(publish_freq_sec=0.02).to_config_dict()["publish_freq_sec"] == 0.02
    with pytest.raises(ValidationError, match="not both"):
        DimSlamConfig(publish_with="rear_lidar", publish_freq_sec=0.02)


def test_its_tf_edge_is_odom_frame_id_to_output_frame_id_as_given() -> None:
    config = DimSlamConfig(odom_frame_id="main/map", output_frame_id="main/M20")
    assert config.tf_frames_global == {"odom": "main/map", "body": "main/M20"}
    assert config.tf_frames_local == {}
    assert config.tf_edges == [("odom", "body")]


def test_every_frame_it_looks_up_is_declared() -> None:
    config = DimSlamConfig(
        lidars=[LidarConfig(frame_id="front"), LidarConfig(frame_id="rear")],
        imus=[ImuConfig(frame_id="rear_imu")],
        odom_sources=[
            SourceConfig(
                parent_frame_id="wheel_odom",
                child_frame_id="wheels",
                pose_variances=Covariance(x=0.1),
            )
        ],
        camera_mode="stereo",
        cameras=[{"frame_id": "left"}, {"frame_id": "right"}],
        rig_frame_id="rig",
        deskew={"enabled": True},
        body_mask={"enabled": True, "root_frame": "robot/base_link"},
    )
    assert set(config.tf_frames_global.values()) == {
        "odom",
        "base_link",
        "front",
        "rear",
        "rear_imu",
        "wheels",
        "left",
        "right",
        "rig",
        "robot/base_link",
    }
    assert config.tf_edges == [("odom", "body")]


def test_a_camera_mode_needs_its_cameras_listed() -> None:
    with pytest.raises(ValidationError, match="needs its cameras listed"):
        DimSlamConfig(camera_mode="mono")


def test_a_config_round_trips_with_its_tf() -> None:
    config = DimSlamConfig(lidars=[LidarConfig(frame_id="front")])
    assert (
        DimSlamConfig(
            **config.model_dump(include={"lidars", "tf_frames_global", "tf_edges"})
        ).tf_frames_global
        == config.tf_frames_global
    )


def test_publish_tf_off_declares_no_edge() -> None:
    assert DimSlamConfig(publish_tf=False).tf_edges == []


def test_its_tf_edges_cannot_be_set_apart_from_its_frame_ids() -> None:
    with pytest.raises(ValidationError, match="set those instead"):
        DimSlamConfig(tf_frames_global={"odom": "odom", "body": "elsewhere"})
