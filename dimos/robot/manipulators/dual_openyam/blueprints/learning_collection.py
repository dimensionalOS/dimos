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

"""Dual OpenYAM Quest collection recording the rig's three D405 cameras."""

from dimos.core.coordination.blueprints import MetaBlueprint, autoconnect
from dimos.imitation.collection.episode_monitor import EpisodeMonitorModule
from dimos.imitation.collection.profile import CollectionProfile
from dimos.imitation.collection.recorder import collect
from dimos.imitation.dataprep.schema import FeatureSpec
from dimos.manipulation.visualization.viser.config import ViserVisualizationConfig
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.damiao.damiao_blueprint import robot_cameras
from dimos.robot.manipulators.dual_openyam.blueprints.leader_collection import (
    DUAL_OPENYAM_CAMERAS,
    dual_openyam_collection_camera,
)
from dimos.robot.manipulators.dual_openyam.blueprints.teleop import build_dual_openyam_webxr
from dimos.robot.manipulators.dual_openyam.joints import DUAL_OPENYAM_JOINTS
from dimos.robot.manipulators.dual_openyam.overhead_camera_tf import OverheadCameraTf
from dimos.teleop.webxr.headset_feed import HeadsetFeedModule

# The connection publishes every joint under its robot name, "arm".
DUAL_OPENYAM_COLLECTION_JOINTS = [f"arm/{name}" for name in DUAL_OPENYAM_JOINTS]

_state = FeatureSpec(
    stream="coordinator_joint_state",
    message_type=JointState,
    field="position",
    dtype="float32",
    shape=(len(DUAL_OPENYAM_COLLECTION_JOINTS),),
    names=DUAL_OPENYAM_COLLECTION_JOINTS,
)
_profile = CollectionProfile(
    observations={
        **{
            f"observation.images.{camera}": FeatureSpec(
                stream=f"{camera}_color_image",
                message_type=Image,
                field="data",
                dtype="video",
                shape=(480, 640, 3),
                names=["height", "width", "channels"],
            )
            for camera in DUAL_OPENYAM_CAMERAS
        },
        "observation.state": _state,
    },
    actions={
        "action": _state.model_copy(
            update={
                "stream": "coordinator_joint_command",
                "source_kind": "joint_position_updates",
            },
            deep=True,
        )
    },
    metadata={"name": "dual-openyam-quest", "robot_type": "dual_openyam"},
)


def build_dual_openyam_quest_collection() -> MetaBlueprint:
    """Quest collection; on the real rig the headset also gets the overhead camera's cloud.

    The cloud goes out on ``scene_pointcloud`` in the world frame, where the sim sends its
    own. Only the newest cloud is sent, not a map, and the recorder takes none of it.
    """
    return autoconnect(
        collect(profile=_profile),
        EpisodeMonitorModule.blueprint(instance_name="episodes"),
        build_dual_openyam_webxr(visualization=ViserVisualizationConfig(host="0.0.0.0")),
        robot_cameras(
            autoconnect(
                *[
                    dual_openyam_collection_camera(name, pointcloud=name == "overhead")
                    for name in DUAL_OPENYAM_CAMERAS
                ],
                OverheadCameraTf.blueprint(instance_name="overhead_camera_tf"),
                HeadsetFeedModule.blueprint(
                    instance_name="overhead_cloud",
                    accumulate=False,
                    cloud_hz=5.0,
                    cloud_voxel_m=0.0075,
                ).remappings(
                    [
                        ("overhead_cloud", "pointcloud", "overhead_pointcloud"),
                        ("overhead_cloud", "vr_cloud", "scene_pointcloud"),
                    ]
                ),
            )
        ),
    )


dual_openyam_quest_collection = autoconnect(build_dual_openyam_quest_collection())
