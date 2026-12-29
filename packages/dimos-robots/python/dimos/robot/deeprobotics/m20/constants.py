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

"""Documented and provisional geometry values for the Lynx M20."""

import math
import struct

# Documented body dimensions in the vendor hardware guide.
BODY_LENGTH_M = 0.82
BODY_WIDTH_M = 0.506

# The official M20 locomotion SDK's stand_height_ default. Verify the PointLIO
# base origin and physical clearance on hardware before planner tuning.
BASE_LINK_HEIGHT_M = 0.48

# Conservative initial MLS clearance. This includes the body above base_link
# and remains a hardware-tuning value rather than a vendor specification.
PLANNING_HEIGHT_M = 0.65

# Vendor AOS H.265 camera streams documented for the M20 internal network.
FRONT_CAMERA_RTSP_URL = "rtsp://10.21.31.103:8554/video1"
REAR_CAMERA_RTSP_URL = "rtsp://10.21.31.103:8554/video2"
# Deep Robotics documents the camera centers relative to the body frame; the vendor publishes no factory calibration.
FRONT_CAMERA_XYZ = (0.37646, 0.0, 0.03738)
REAR_CAMERA_XYZ = (-0.37646, 0.0, 0.03738)
# Hip pitch and knee of the vendor SDK's standing pose; front knees fold back, hind knees forward.
STAND_JOINT_POSITIONS = {
    **{f"{leg}_hipx_joint": 0.0 for leg in ("fl", "fr", "hl", "hr")},
    **{f"{leg}_hipy_joint": -0.3 for leg in ("fl", "fr")},
    **{f"{leg}_knee_joint": 0.6 for leg in ("fl", "fr")},
    **{f"{leg}_hipy_joint": 0.3 for leg in ("hl", "hr")},
    **{f"{leg}_knee_joint": -0.6 for leg in ("hl", "hr")},
}

# Seconds without a new cmd_vel before velocity is zeroed (the vendor bridge's watchdog).
CMD_VEL_TIMEOUT_S = 0.4

# The robot's body frame, the vendor URDF's root
BASE_FRAME = "base_link"
# The odometry frame of dimSLAM and of the vendor LIO (base_link hangs off it)
MAP_FRAME = "map"
# The frame the ray tracer, planners and premap work in: relocalization places the premap in it
# once and then moves world -> map (identity until a fix moves it)
WORLD_FRAME = "world"

# Lidar mounts in base_link from the vendor URDF, each Airy looking straight out
# its end of the body with its spin axis level.
FRONT_LIDAR_XYZ_M = (0.32028, 0.0, -0.013)
REAR_LIDAR_XYZ_M = (-0.32028, 0.0, -0.013)

# Lidar mounts (roll, pitch, yaw) from the vendor driver's node_driver/config/config.yaml: x up, the spin axis out its end.
FRONT_LIDAR_RPY = (0.0, -math.pi / 2, math.pi)
REAR_LIDAR_RPY = (0.0, -math.pi / 2, 0.0)
FRONT_LIDAR_FRAME = "front_lidar"
REAR_LIDAR_FRAME = "rear_lidar"
# Relocalization tries a match on every Nth sweep of the Airys (a count, not a timer): about once a second at their 10 Hz, as Jeff asked
RELOCALIZATION_EVERY_SWEEPS = 10

# The Airys' streams on AOS's eth0 (vendor config.yaml): multicast group, lidar address, MSOP/DIFOP/IMU ports.
FRONT_LIDAR_GROUP = "224.10.10.201"
REAR_LIDAR_GROUP = "224.10.10.202"
FRONT_LIDAR_IP = "10.21.33.201"
REAR_LIDAR_IP = "10.21.33.202"
FRONT_LIDAR_PORTS = (6691, 7781, 6681)
REAR_LIDAR_PORTS = (6692, 7782, 6682)

# The body IMU in base_link: position from the vendor MJCF's imu_site, turn as yesense_node undoes it (+90 deg about x).
IMU_FRAME = "imu_link"
IMU_XYZ_M = (0.0632, -0.0268, -0.0435)
IMU_MOUNT_RPY_RAD = (math.pi / 2, 0.0, 0.0)
# the M20 Yesense's output frame length (yesense_node's data_proc length)
YESENSE_FRAME_BYTES = 0x31

# NOS cores for DimSLAM: two of its isolated A76s (4-7); the Host and everything else stay on 0-3 (install_dimos_host.sh).
NOS_SLAM_CPUS = (4, 5)
# NOS's last big core: the Airy drivers (the vendor's isolcpus keeps everything else off it); the router takes core 6
NOS_LIDAR_CPUS = (7,)

# s per Airy sweep: the vendor's 10 Hz spin
AIRY_SWEEP_S = 0.1

# The navigation stack's map voxel (m), the planner's wall clearance (m), and its viz rate (Hz) and sweep (cells).
VOXEL_SIZE_M = 0.08
WALL_CLEARANCE_M = 0.07
PLANNER_VIZ_HZ = 2.0
PLANNER_VIZ_SWEEP_CELLS = 1

# Vendor /MOTION_INFO motion states
MOTION_STAND = 1
MOTION_SIT = 4
MOTION_RL_CONTROL = 17

# Vendor gait codes: Basic, and the agile flat-ground and stair navigation gaits
GAIT_BASIC = 0x1001
GAIT_FLAT_AGILE = 0x3002
GAIT_STAIR_AGILE = 0x3003

# basic_server ControlUsageMode for autonomous navigation
USAGE_MODE_NAVIGATION = 1

# basic_server Charge command values
CHARGE_COMMAND_STOP = 0
CHARGE_COMMAND_START = 1

# basic_server BasicStatus.Charge states
CHARGE_IDLE = 0
CHARGE_ENTERING = 1
CHARGE_CHARGING = 2
CHARGE_EXITING = 3
CHARGE_ERROR = 4
CHARGE_ON_DOCK = 5

# basic_server error codes that explain a failed dock or undock
CHARGE_ERROR_NAMES = {
    0x8501: "location timeout",
    0x8502: "reflector localization failed to start",
    0x8503: "no location, reflectors not found",
    0x8506: "no current from the dock",
    0x8509: "dock entry timeout",
    0x8510: "dock exit timeout",
}

# basic_server APDU header: magic, payload length, message ID, encoding, 7 reserved bytes
BASIC_SERVER_MAGIC = bytes.fromhex("eb91eb90")
BASIC_SERVER_HEADER = struct.Struct("<4sHHB7s")
# the APDU encoding byte for a JSON payload
BASIC_SERVER_JSON_ENCODING = 1

# basic_server APDU (Type, Command) pairs
BASIC_SERVER_MODE_TYPE = 1101
BASIC_SERVER_MODE_COMMAND = 5
BASIC_SERVER_LIGHT_COMMAND = 2
BASIC_SERVER_HEARTBEAT_TYPE = 100
BASIC_SERVER_HEARTBEAT_COMMAND = 100
# how often the heartbeat goes to basic_server, which expects one at a steady rate
BASIC_SERVER_HEARTBEAT_PERIOD_S = 0.5
BASIC_SERVER_REPORT_TYPE = 1002
BASIC_SERVER_ERROR_LIST_COMMAND = 3
BASIC_SERVER_BATTERY_STATUS_COMMAND = 5
BASIC_SERVER_BASIC_STATUS_COMMAND = 6
BASIC_SERVER_CHARGE_TYPE = 2
BASIC_SERVER_CHARGE_COMMAND = 24
# Largest APDU payload: its length field is 16 bits, as is a UDP datagram's
BASIC_SERVER_MAX_PAYLOAD_BYTES = 0xFFFF

# The image width (px) the M20 camera calibration's focal length was taken at; another width scales it by width / this.
FOCAL_REFERENCE_WIDTH_PX = 1280
