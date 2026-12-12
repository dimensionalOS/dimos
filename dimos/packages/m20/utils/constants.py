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
"""The M20 as a USD, and the frames of it its other hardware mounts on: the real modules and their simulated twins share these."""

"""The M20's constants, read from m20/constants.yaml (the values and why each is what it is are there)."""

import math
from pathlib import Path

import yaml

_YAML = yaml.safe_load((Path(__file__).parents[1] / "constants.yaml").read_text())


def _radians(degrees: list[float]) -> tuple[float, float, float]:
    roll, pitch, yaw = (math.radians(d) for d in degrees)
    return (roll, pitch, yaw)


def _xyz(values: list[float]) -> tuple[float, float, float]:
    x, y, z = values
    return (float(x), float(y), float(z))


def _ports(values: list[int]) -> tuple[int, int, int]:
    msop, difop, imu = values
    return (msop, difop, imu)


BODY_LENGTH_M: float = _YAML["body_length_m"]
BODY_WIDTH_M: float = _YAML["body_width_m"]
BASE_LINK_HEIGHT_M: float = _YAML["base_link_height_m"]
PLANNING_HEIGHT_M: float = _YAML["planning_height_m"]
CMD_VEL_TIMEOUT_S: float = _YAML["cmd_vel_timeout_s"]
BASE_FRAME: str = _YAML["base_frame"]
MAP_FRAME: str = _YAML["map_frame"]
WORLD_FRAME: str = _YAML["world_frame"]
FRONT_LIDAR_XYZ_M = _xyz(_YAML["front_lidar_xyz_m"])
REAR_LIDAR_XYZ_M = _xyz(_YAML["rear_lidar_xyz_m"])
FRONT_LIDAR_RPY = _radians(_YAML["front_lidar_rpy_deg"])
REAR_LIDAR_RPY = _radians(_YAML["rear_lidar_rpy_deg"])
FRONT_LIDAR_GROUP: str = _YAML["front_lidar_group"]
REAR_LIDAR_GROUP: str = _YAML["rear_lidar_group"]
FRONT_LIDAR_IP: str = _YAML["front_lidar_ip"]
REAR_LIDAR_IP: str = _YAML["rear_lidar_ip"]
FRONT_LIDAR_PORTS = _ports(_YAML["front_lidar_ports"])
REAR_LIDAR_PORTS = _ports(_YAML["rear_lidar_ports"])
IMU_MOUNT_RPY_RAD = _radians(_YAML["imu_mount_rpy_deg"])
YESENSE_FRAME_BYTES: int = _YAML["yesense_frame_bytes"]
NOS_SLAM_CPUS: tuple[int, ...] = tuple(_YAML["nos_slam_cpus"])
NOS_LIDAR_CPUS: tuple[int, ...] = tuple(_YAML["nos_lidar_cpus"])
AIRY_SWEEP_S: float = _YAML["airy_sweep_s"]
VOXEL_SIZE_M: float = _YAML["voxel_size_m"]
WALL_CLEARANCE_M: float = _YAML["wall_clearance_m"]
PLANNER_VIZ_HZ: float = _YAML["planner_viz_hz"]
PLANNER_VIZ_SWEEP_CELLS: int = _YAML["planner_viz_sweep_cells"]
PRE_TRACE_SUBSAMPLE: int = _YAML["pre_trace_subsample"]
