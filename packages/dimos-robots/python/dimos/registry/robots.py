# Copyright 2025-2027 Dimensional Inc.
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

# This file is auto-generated. Do not edit manually.
# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "alfred-keyboard-teleop": "dimos.robot.diy.alfred.blueprints.alfred_keyboard_teleop:alfred_keyboard_teleop",
    "alfred-mls-nav": "dimos.robot.diy.alfred.blueprints.alfred_mls_nav:alfred_mls_nav",
    "alfred-mls-nav-lidar": "dimos.robot.diy.alfred.blueprints.alfred_mls_nav_lidar:alfred_mls_nav_lidar",
    "alfred-nav": "dimos.robot.diy.alfred.blueprints.alfred_nav:alfred_nav",
    "coordinator-flowbase": "dimos.robot.flowbase.blueprints.flowbase:coordinator_flowbase",
    "m20": "dimos.robot.deeprobotics.m20.blueprints.m20:m20",
    "m20-sim2": "dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2:m20_sim2",
    "m20-sim2-traffic": "dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2:m20_sim2_traffic",
    "m20-sim2-v3966": "dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2:m20_sim2_v3966",
    "m20-sim2-walk": "dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2:m20_sim2_walk",
    "mid360-pointlio-ray-trace": "dimos.robot.assembly.blueprints.mid360_pointlio_map:mid360_pointlio_ray_trace",
    "mid360-pointlio-voxels": "dimos.robot.assembly.blueprints.mid360_pointlio_map:mid360_pointlio_voxels",
    "mid360-realsense-record": "dimos.robot.assembly.mid360_realsense_30:mid360_realsense_record",
    "mid360-realsense-record-with-pcap": "dimos.robot.assembly.mid360_realsense_30:mid360_realsense_record_with_pcap",
    "r1pro-coordinator": "dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_coordinator:r1pro_coordinator",
    "r1pro-manipulation": "dimos.robot.galaxea.r1pro.blueprints.manipulation.r1pro_manipulation:r1pro_manipulation",
    "r1pro-nav": "dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_nav:r1pro_nav",
    "r1pro-planar-preview": "dimos.robot.galaxea.r1pro.blueprints.manipulation.r1pro_planar_preview:r1pro_planar_preview",
}


all_modules: dict[str, str] = {
    "aic-loop": "dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop.AicLoop",
    "aic-loop-pim-upgraded": "dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop.AicLoopPimUpgraded",
    "aic-loop-v3966": "dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop.AicLoopV3966",
    "alfred-mount-tf": "dimos.robot.diy.alfred.mount_tf.AlfredMountTf",
    "echo": "dimos.robot.deeprobotics.m20.hosts_smoke.Echo",
    "flow-base-connection": "dimos.robot.flowbase.connection.FlowBaseConnection",
    "flow-base-coordinator": "dimos.robot.flowbase.modules.flowbase_coordinator.FlowBaseCoordinator",
    "head-camera-info": "dimos.robot.galaxea.r1pro.head_cameras.HeadCameraInfo",
    "head-left-camera": "dimos.robot.galaxea.r1pro.head_cameras.HeadLeftCamera",
    "head-right-camera": "dimos.robot.galaxea.r1pro.head_cameras.HeadRightCamera",
    "m20-airy-sim": "dimos.robot.deeprobotics.m20.sim2.sensors.modules.airy.M20AirySim",
    "m20-body": "dimos.robot.deeprobotics.m20.sim2.modules.robot.M20Body",
    "m20-camera-relay": "dimos.robot.deeprobotics.m20.camera.M20CameraRelay",
    "m20-camera-sim": "dimos.robot.deeprobotics.m20.sim2.sensors.modules.cameras.M20CameraSim",
    "m20-connection": "dimos.robot.deeprobotics.m20.connection.M20Connection",
    "m20-controller": "dimos.robot.deeprobotics.m20.controller.module.M20Controller",
    "m20-controller-client": "dimos.robot.deeprobotics.m20.controller.service.M20ControllerClient",
    "m20-controller-sim": "dimos.robot.deeprobotics.m20.sim2.modules.controller.M20ControllerSim",
    "m20-ctrl-mcu": "dimos.robot.deeprobotics.m20.ctrlmcu.module.M20CtrlMcu",
    "m20-dock-detector": "dimos.robot.deeprobotics.m20.controller.dock_detector.M20DockDetector",
    "m20-standing-joint-state": "dimos.robot.deeprobotics.m20.model.M20StandingJointState",
    "m20-yesense-imu-sim": "dimos.robot.deeprobotics.m20.sim2.sensors.modules.yesense.M20YesenseImuSim",
    "mid360-realsense-recorder": "dimos.robot.assembly.mid360_realsense_30.Mid360RealsenseRecorder",
    "mid360-realsense-static-tf": "dimos.robot.assembly.mid360_realsense_30.Mid360RealsenseStaticTf",
    "ping": "dimos.robot.deeprobotics.m20.hosts_smoke.Ping",
    "r1-pro-connection": "dimos.robot.galaxea.r1pro.connection.R1ProConnection",
    "r1-pro-coordinator": "dimos.robot.galaxea.r1pro.coordinator.R1ProCoordinator",
    "r1-pro-head-depth": "dimos.robot.galaxea.r1pro.head_depth.R1ProHeadDepth",
    "r1-pro-lio": "dimos.robot.galaxea.r1pro.lio.R1ProLio",
    "r1-pro-point-lio": "dimos.robot.galaxea.r1pro.lio.R1ProPointLio",
    "sim-m20-world": "dimos.simulation.m20_sim.world.SimM20World",
    "sim-slam": "dimos.robot.deeprobotics.m20.sim2.modules.slam.SimSlam",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.visualization.rerun.urdf_robot": "dimos-visualization",
    "dimos.visualization.rerun.websocket_server": "dimos-visualization",
}
