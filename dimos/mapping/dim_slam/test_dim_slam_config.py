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

from dataclasses import replace
from typing import get_type_hints

from pydantic import ValidationError
import pytest

from dimos.core.coordination.blueprints import autoconnect, config_defaults
from dimos.core.stream import In
from dimos.core.tf_module import TfModule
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
        lambda: ImuConfig(frame="imu", gyro_noise=0.1),
        lambda: LidarConfig(frame="lidar", voxel=0.1),
        lambda: SourceConfig(parent="a", child="b", variance=1.0),
        lambda: MapConfig(size=1.0),
        lambda: DimSlamConfig(lidars=[{"frame": "lidar", "keep_every": 3, "bogus": 1}]),
    ],
)
def test_an_unknown_nested_field_is_refused(build) -> None:
    with pytest.raises(ValidationError, match="Extra inputs are not permitted"):
        build()


def test_a_valid_config_still_builds() -> None:
    config = DimSlamConfig(
        lidars=[LidarConfig(frame="front_lidar")],
        imus=[ImuConfig(frame="front_lidar", gyro_variance=1e-6)],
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


def test_its_tf_is_odom_to_body_by_default() -> None:
    config = DimSlamConfig()
    assert config.tf_frames_local == {"odom": "odom", "body": "base_link"}
    assert config.tf_edges == [("odom", "body")]
    assert config.to_config_dict()["publish_tf"] is True


def test_it_publishes_tf_only_when_odom_to_body_is_declared() -> None:
    assert DimSlamConfig(tf_edges=[]).to_config_dict()["publish_tf"] is False


def test_the_process_gets_roles_not_frame_ids() -> None:
    config = DimSlamConfig(
        tf_frames_local={"odom": "map", "body": "robot/base_link", "front": "front_lidar/link"},
        lidars=[LidarConfig(frame="front")],
        odom_sources=[SourceConfig(parent="odom", child="body", pose_variances=Covariance(x=0.1))],
    )
    wire = config.to_config_dict()
    assert wire["lidars"][0]["frame"] == "front"
    assert {"odom_frame_id", "output_frame_id"}.isdisjoint(wire)
    assert config.odom_sources[0].kind == "pose"


def test_a_camera_mode_needs_its_cameras_listed() -> None:
    with pytest.raises(ValidationError, match="needs its cameras listed"):
        DimSlamConfig(camera_mode="mono")


def test_two_robots_each_with_its_own_dimslam_get_their_own_frames() -> None:
    blueprint = autoconnect(
        DimSlam.blueprint(tf_frames_local={"odom": "map", "body": "base_link"}).namespace("left"),
        DimSlam.blueprint(tf_frames_local={"odom": "map", "body": "base_link"}).namespace("right"),
    ).solidify()
    atoms = [
        replace(atom, kwargs={**config_defaults(atom.module), **atom.kwargs})
        for atom in blueprint.active_blueprints
    ]
    assert sorted(edge for atom in atoms for edge in DimSlam.edge_ids_of(atom)) == [
        ("left/map", "left/base_link"),
        ("right/map", "right/base_link"),
    ]
    TfModule.blueprint_checks(atoms)
