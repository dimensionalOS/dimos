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

"""G1/GR00T and device-owned sensor USDs attached through HardwareModule."""

from functools import partial
from pathlib import Path

from dimos.core.coordination.blueprints import autoconnect
from dimos.mapping.voxels.module import VoxelGridMapper
from dimos.robot.assets.model import UsdModel
from dimos.robot.unitree.g1.modules.sim2_policy import G1PolicyConfig, G1PolicyModule
from dimos.robot.unitree.g1.modules.sim2_scene import TORSO, G1Desk
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers.mujoco import MujocoRenderer
from dimos.sim2.sensors.encoder.modules.encoder import EncoderConfig, SimJointEncoderModule
from dimos.sim2.sensors.imu.modules.imu import ImuConfig, SimImuModule
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.mid360 import Mid360Returns, Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.utils.data import LfsPath

IMU = ImuConfig("imu", orientation="ideal")
# Joint states at GR00T's rate, one per policy period.
ENCODERS = EncoderConfig(joints=None, hz=1e9 / G1PolicyConfig().period_ns)
# The desk scene authors its camera mount with optical axes.
CAMERA = CameraConfig("camera_optical", mount_axes="ros")
LIDAR_MODEL = UsdModel.from_file(Path(__file__).parents[2] / "assets/mid360.usda")
LIDAR = LidarConfig(
    "mid360/lidar_link",
    pattern=partial(
        Mid360Scan,
        LfsPath("ffcf65673d32a4bdaa42db93e4de67bf/mid360_pattern/fourier.npz"),
        downsample=10,
    ),
    min_range=0.16,
    response=Mid360Returns,
    # The vendor head mesh seals the optical window, so optical queries skip that link (collisions keep it).
    excluded_bodies=(
        TORSO + "/head_body",
        "lidar_mount/mid360/lidar_link/lidar_link_body",
    ),
)


_imu = SimImuModule.attach(
    G1Desk.mounts.imu_mount, instance_name="imu", sensor=IMU, publish_sim_time=True
).remappings([(SimImuModule, "imu", "imu"), (SimImuModule, "sim_imu", "sim_imu")])
_camera = SimCameraModule.attach(G1Desk.mounts.camera_mount, instance_name="camera", sensor=CAMERA)
_lidar = SimLidarModule.attach(
    G1Desk.mounts.lidar_mount,
    instance_name="lidar",
    sensor=LIDAR,
    lidar_backend="auto",
    usd=LIDAR_MODEL,
).remappings([(SimLidarModule, "lidar", "lidar_raw"), (SimLidarModule, "pointcloud", "pointcloud")])
_scene = G1Desk.blueprint(instance_name="scene")

unitree_g1_sim2 = autoconnect(
    _imu,
    _camera,
    CameraRenderModule.blueprint(
        renderer=MujocoRenderer, cameras=tuple(atom.name for atom in _camera.active_blueprints)
    ),
    _lidar,
    _scene,
    SimModule.blueprint(
        backend=MujocoBackend,
        # As often as the fastest reader samples the world.
        observation_hz=max(IMU.hz, LIDAR.motion_hz),
        # Fixed steps that never drop sim time, so each of GR00T's 20 ms periods gets its readings.
        wall_time=False,
    ),
    SimJointEncoderModule.blueprint(sensor=ENCODERS, publish_sim_time=True),
    VoxelGridMapper.blueprint(
        device="CPU:0", carve_columns=False, block_count=100_000, emit_every=5
    ).remappings([(VoxelGridMapper, "lidar", "pointcloud")]),
    G1PolicyModule.blueprint(),
).global_config(viewer="none", transport="zenoh", n_workers=8)
