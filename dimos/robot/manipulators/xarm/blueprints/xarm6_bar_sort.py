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

"""The bench xArm6 for bar sorting: xarm6-grasp's stack, slow and smooth.

``dimos run xarm6-bar-sort --xarmconnection.ip 192.168.1.210``
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.mapping.pointclouds.riding_box_filter import RidingBox
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.common.blueprints import manipulation_mapping
from dimos.robot.manipulators.xarm.blueprints.basic import xarm_coordinator
from dimos.robot.manipulators.xarm.blueprints.grasp import (
    XARM_GRASP_VOXEL_SIZE,
    XARM_GRASP_WORKSPACE_RADIUS,
)
from dimos.robot.manipulators.xarm.config import (
    XARM_ARMS,
    XARM_GRIPPER_MAP_CUT,
    make_xarm_model_config,
    xarm_model,
)

# Hand-eye calibration of the D435 wrist mount on the bench xArm6 (2026-11-09, 13 of
# 20 views, probe error 1.6 mm).
XARM6_BENCH_WRIST_CAMERA = Transform(
    translation=Vector3(x=0.08132601244315499, y=-0.02216550212983775, z=0.02788378143567926),
    rotation=Quaternion(
        0.6071333210616553, 0.004480920684506553, 0.7945867477024705, 0.0009757981730232702
    ),
    frame_id="link6",
    child_frame_id="camera_link",
)

# Depth smears off the finger edges, 19 cm from the camera, into points just past the
# fingertips; these keep them out of the map. The gap between the fingers stays seen.
XARM_FINGER_EDGE_CUTS = [
    RidingBox(
        name=f"finger_edge_{side}",
        frame_id="link_tcp",
        center=(-0.045, y, 0.06),
        size=(0.11, 0.06, 0.11),
    )
    for side, y in (("l", 0.06), ("r", -0.06))
]

# Everything within 28 cm of the lens: depth smears off the gripper's and the arm's own
# edges there. What the camera saw from farther away stays in the map.
XARM_CAMERA_NEAR_CUT = RidingBox(
    name="camera_near",
    frame_id="camera_color_optical_frame",
    center=(0.0, 0.0, 0.14),
    size=(0.8, 0.8, 0.28),
)

# Joint speed and acceleration caps, as fractions of the arm's limits: a move's own
# speed_scale only lowers them. Unblended, each path corner is a step in joint velocity
# the arm jolts at; a 0.02 rad blend rounds it off, staying within 1 deg of the
# collision-checked path (a cubic fit strayed 9 deg). The bar-sort policy runs moves near
# bars and basket rims at 0.6 of these caps, moves through open air at the full caps.
BAR_SORT_TIMING = {
    "backend": "roboplan_toppra",
    "velocity_scale": 0.5,  # 12-02: 0.35 -> 0.5 once the stops between moves were cut
    "acceleration_scale": 0.3,
    "max_blend_deviation": 0.02,
}

# The stock map spares every voxel within 20 cm of where a ray ends, and every voxel a
# ray only grazes: on a table that is everything a bar ever stood on, so a bar taken
# away stays in the map and blocks the next grasp beside it. Within one voxel or two of a
# surface is spared here, and a grazing miss only while the voxel was seen in the last
# 2 s (30 frames at 15 fps).
BAR_SORT_VOXEL_MAP = {"grace_depth": 0.02, "graze_recent_frames": 30}

# The planner does not follow the gripper; it holds its joints where the URDF puts
# them, fully open (8.9 cm between the pads). Near a bar the policy opens at most
# 5.6 cm, so the planning model holds the gripper at 0.34 rad: 5.7 cm between the
# pads. Each finger's outside is then 1.6 cm nearer the bar, which is the room a
# grasp beside a basket wall needs.
XARM_BAR_SORT_GRIPPER_DRIVE = float(os.environ.get("XARM_BAR_SORT_GRIPPER_DRIVE", "0.34"))


def _gripper_held_at(config: RobotModelConfig, drive: float) -> RobotModelConfig:
    """The model with the xArm Gripper's joints fixed at ``drive`` rad (they all mimic it)."""
    loaded = config.model.load()
    root = ET.fromstring(loaded.xml)
    for joint in root.findall("joint"):
        name = joint.get("name", "")
        if joint.get("type") != "revolute" or not name.endswith(_XARM_GRIPPER_JOINTS):
            continue
        origin = joint.find("origin")
        if origin is None:
            origin = ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
        axis_el = joint.find("axis")
        axis = np.array(
            [
                float(v)
                for v in (axis_el.get("xyz", "1 0 0") if axis_el is not None else "1 0 0").split()
            ]
        )
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        held = Rotation.from_euler("xyz", rpy) * Rotation.from_rotvec(
            axis / np.linalg.norm(axis) * drive
        )
        origin.set("rpy", " ".join(f"{v:.9f}" for v in held.as_euler("xyz")))
        joint.set("type", "fixed")
        for tag in ("axis", "limit", "mimic", "dynamics"):
            for child in joint.findall(tag):
                joint.remove(child)
    model = RobotModel.from_urdf_string(
        ET.tostring(root, encoding="unicode"), package_paths=loaded.package_paths
    )
    return config.model_copy(update={"model": model})


_XARM_GRIPPER_JOINTS = (
    "drive_joint",
    "left_finger_joint",
    "left_inner_knuckle_joint",
    "right_outer_knuckle_joint",
    "right_finger_joint",
    "right_inner_knuckle_joint",
)

_model = _gripper_held_at(
    make_xarm_model_config(
        6,
        robot_type=XARM_ARMS["xarm6"][1],
        robot="arm",
        base_pose=PoseStamped(frame_id="world"),
        tf_extra_links=["link6"],
    ),
    XARM_BAR_SORT_GRIPPER_DRIVE,
)

xarm6_bar_sort = autoconnect(
    ManipulationModule.blueprint(
        gripper_tasks={"manipulator": "arm_gripper"},
        model=_model,
        static_transforms=[XARM6_BENCH_WRIST_CAMERA],
        planning_timeout=10.0,
        visualization={"backend": "viser"},
        world_frame="world",
        voxel_map_resolution=XARM_GRASP_VOXEL_SIZE,
        trajectory_parametrization=BAR_SORT_TIMING,
    ),
    RealSenseCamera.blueprint(enable_pointcloud=True),
    manipulation_mapping(
        self_filter_model=xarm_model("xarm6", robot="arm"),
        voxel_size=XARM_GRASP_VOXEL_SIZE,
        workspace_radius_m=XARM_GRASP_WORKSPACE_RADIUS,
        riding_boxes=[XARM_GRIPPER_MAP_CUT, *XARM_FINGER_EDGE_CUTS, XARM_CAMERA_NEAR_CUT],
        voxel_map=BAR_SORT_VOXEL_MAP,
    ),
    xarm_coordinator("xarm6"),
)
