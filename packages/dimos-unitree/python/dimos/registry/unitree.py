# Copyright 2025-2026 Dimensional Inc.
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
    "demo-error-on-name-conflicts": "dimos.robot.unitree.demo_error_on_name_conflicts:demo_error_on_name_conflicts",
    "go2-dds": "dimos.robot.unitree.go2.dds.blueprints:go2_dds",
    "go2-dds-mid360": "dimos.robot.unitree.go2.dds.blueprints:go2_dds_mid360",
    "go2-localize": "dimos.robot.unitree.go2.blueprints.smart.go2_localize:go2_localize",
    "go2-nav": "dimos.robot.unitree.go2.dds.blueprints:go2_nav",
    "go2-nav-hosted": "dimos.robot.unitree.go2.blueprints.navigation.go2_nav_hosted:go2_nav_hosted",
    "go2-nav-l1": "dimos.robot.unitree.go2.dds.blueprints:go2_nav_l1",
    "go2-nav-viewer": "dimos.robot.unitree.go2.dds.blueprints:go2_nav_viewer",
    "go2-nav-viewer-mesh": "dimos.robot.unitree.go2.blueprints.navigation.go2_nav_hosted:go2_nav_viewer_mesh",
    "go2-sim": "dimos.robot.unitree.go2.blueprints.basic.go2_sim:go2_sim",
    "go2-sim-nav": "dimos.robot.unitree.go2.blueprints.navigation.go2_sim_nav:go2_sim_nav",
    "go2-sim-nav-episode": "dimos.robot.unitree.go2.blueprints.navigation.go2_sim_nav_episode:go2_sim_nav_episode",
    "go2-sim-patrol": "dimos.robot.unitree.go2.blueprints.navigation.go2_sim_patrol:go2_sim_patrol",
    "teleop-hosted-go2-multicam": "dimos.robot.unitree.go2.blueprints.teleop_hosted:teleop_hosted_go2_multicam",
    "teleop-hosted-go2-transport": "dimos.robot.unitree.go2.blueprints.teleop_hosted:teleop_hosted_go2_transport",
    "teleop-phone-go2": "dimos.robot.unitree.go2.blueprints.teleop_phone:teleop_phone_go2",
    "teleop-phone-go2-fleet": "dimos.robot.unitree.go2.blueprints.teleop_phone:teleop_phone_go2_fleet",
    "teleop-webxr-go2": "dimos.robot.unitree.go2.blueprints.teleop_webxr:teleop_webxr_go2",
    "unitree-g1": "dimos.robot.unitree.g1.blueprints.unitree_g1:unitree_g1",
    "unitree-g1-groot": "dimos.robot.unitree.g1.blueprints.basic.unitree_g1_groot:unitree_g1_groot",
    "unitree-g1-groot-wbc": "dimos.robot.unitree.g1.blueprints.primitive.unitree_g1_groot_wbc:unitree_g1_groot_wbc",
    "unitree-g1-replay-mesh": "dimos.robot.unitree.g1.blueprints.basic.unitree_g1_replay_mesh:unitree_g1_replay_mesh",
    "unitree-g1-sim-office": "dimos.robot.unitree.g1.blueprints.sim.unitree_g1_sim_office:unitree_g1_sim_office",
    "unitree-g1-sim-office-three": "dimos.robot.unitree.g1.blueprints.sim.unitree_g1_sim_office_three:unitree_g1_sim_office_three",
    "unitree-g1-teleop": "dimos.robot.unitree.g1.blueprints.basic.unitree_g1_teleop:unitree_g1_teleop",
    "unitree-go2": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2:unitree_go2",
    "unitree-go2-agentic": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_agentic:unitree_go2_agentic",
    "unitree-go2-agentic-cockpit": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_agentic_cockpit:unitree_go2_agentic_cockpit",
    "unitree-go2-agentic-huggingface": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_agentic_huggingface:unitree_go2_agentic_huggingface",
    "unitree-go2-agentic-ollama": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_agentic_ollama:unitree_go2_agentic_ollama",
    "unitree-go2-basic": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_basic:unitree_go2_basic",
    "unitree-go2-cockpit": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2_cockpit:unitree_go2_cockpit",
    "unitree-go2-coordinator": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_coordinator:unitree_go2_coordinator",
    "unitree-go2-detection": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2_detection:unitree_go2_detection",
    "unitree-go2-fleet": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_fleet:unitree_go2_fleet",
    "unitree-go2-hol-path-controller": "dimos.robot.unitree.go2.blueprints.navigation.unitree_go2_hol_path_controller:unitree_go2_hol_path_controller",
    "unitree-go2-holonomic-benchmark": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_holonomic_benchmark:unitree_go2_holonomic_benchmark",
    "unitree-go2-holonomic-controller": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_holonomic_controller:unitree_go2_holonomic_controller",
    "unitree-go2-joystick-record": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_joystick_record:unitree_go2_joystick_record",
    "unitree-go2-map": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2:unitree_go2_map",
    "unitree-go2-markers": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2:unitree_go2_markers",
    "unitree-go2-memory": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2:unitree_go2_memory",
    "unitree-go2-mid360-record": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_mid360_record:unitree_go2_mid360_record",
    "unitree-go2-multi": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_multi:unitree_go2_multi",
    "unitree-go2-multi-teleop": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_multi_teleop:unitree_go2_multi_teleop",
    "unitree-go2-ros": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2_ros:unitree_go2_ros",
    "unitree-go2-rpp-benchmark": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_rpp_benchmark:unitree_go2_rpp_benchmark",
    "unitree-go2-rpp-controller": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_rpp_controller:unitree_go2_rpp_controller",
    "unitree-go2-security": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_security:unitree_go2_security",
    "unitree-go2-sim-office": "dimos.robot.unitree.go2.blueprints.sim.unitree_go2_sim_office:unitree_go2_sim_office",
    "unitree-go2-spatial": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2_spatial:unitree_go2_spatial",
    "unitree-go2-temporal-memory": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_temporal_memory:unitree_go2_temporal_memory",
    "unitree-go2-typesafe": "dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_typesafe:unitree_go2_typesafe",
    "unitree-go2-vlm-stream-test": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2_vlm_stream:unitree_go2_vlm_stream_test",
    "unitree-go2-webrtc-keyboard-teleop": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_webrtc_keyboard_teleop:unitree_go2_webrtc_keyboard_teleop",
    "unitree-go2-webrtc-rage-keyboard-teleop": "dimos.robot.unitree.go2.blueprints.basic.unitree_go2_webrtc_rage_keyboard_teleop:unitree_go2_webrtc_rage_keyboard_teleop",
}


all_modules: dict[str, str] = {
    "g1-body-sim": "dimos.robot.unitree.g1.modules.body_sim.G1BodySim",
    "g1-collection-recorder": "dimos.robot.unitree.g1.blueprints.basic.unitree_g1_teleop.G1CollectionRecorder",
    "g1-high-level-dds-sdk": "dimos.robot.unitree.g1.effectors.high_level.dds_sdk.G1HighLevelDdsSdk",
    "g1-high-level-web-rtc": "dimos.robot.unitree.g1.effectors.high_level.webrtc.G1HighLevelWebRtc",
    "g1-manipulation-module": "dimos.robot.unitree.g1.blueprints.basic.unitree_g1_teleop.G1ManipulationModule",
    "g1-replay": "dimos.robot.unitree.g1.g1_replay.G1Replay",
    "g1-walker": "dimos.robot.unitree.g1.modules.walker.G1Walker",
    "g1-whole-body-connection": "dimos.robot.unitree.g1.effectors.low_level.groot_wholebody.G1WholeBodyConnection",
    "go2-audio-bridge-module": "dimos.robot.unitree.go2.modules.go2_audio_bridge.Go2AudioBridgeModule",
    "go2-base": "dimos.robot.unitree.go2.base.Go2Base",
    "go2-body-sim": "dimos.robot.unitree.go2.modules.body_sim.Go2BodySim",
    "go2-command-module": "dimos.robot.unitree.go2.modules.go2_command.Go2CommandModule",
    "go2-connection": "dimos.robot.unitree.go2.connection.GO2Connection",
    "go2-coordinator": "dimos.robot.unitree.go2.coordinator.Go2Coordinator",
    "go2-fleet-connection": "dimos.robot.unitree.go2.fleet_connection.Go2FleetConnection",
    "go2-front-camera-sim": "dimos.robot.unitree.go2.modules.webrtc_sim.Go2FrontCameraSim",
    "go2-l1-lidar": "dimos.robot.unitree.go2.dds.module.GO2L1Lidar",
    "go2-memory": "dimos.robot.unitree.go2.blueprints.smart.unitree_go2.Go2Memory",
    "go2-mid360-recorder": "dimos.robot.unitree.go2.go2_mid360_recorder.Go2Mid360Recorder",
    "go2-mid360-static-tf": "dimos.robot.unitree.go2.go2_mid360_static_transforms.Go2Mid360StaticTf",
    "go2-replay": "dimos.robot.unitree.go2.replay.Go2Replay",
    "go2-web-rtc-sim": "dimos.robot.unitree.go2.modules.webrtc_sim.Go2WebRtcSim",
    "keyboard-teleop": "dimos.robot.unitree.keyboard_teleop.KeyboardTeleop",
    "module-a": "dimos.robot.unitree.demo_error_on_name_conflicts.ModuleA",
    "module-b": "dimos.robot.unitree.demo_error_on_name_conflicts.ModuleB",
    "mujoco-g1-connection": "dimos.simulation.engines.mujoco_g1_connection.MujocoG1Connection",
    "sim-go2-world": "dimos.simulation.go2_sim.world.SimGo2World",
    "unitree-skill-container": "dimos.robot.unitree.unitree_skill_container.UnitreeSkillContainer",
}


all_commands: dict[str, str] = {
    "go2tool": "dimos.robot.unitree.subcommands.go2tool",
    "hardware g1": "dimos.robot.unitree.subcommands.hardware.g1",
    "map global": "dimos.robot.unitree.subcommands.map.global_",
    "map replay": "dimos.robot.unitree.subcommands.map.replay",
    "map replay-marker": "dimos.robot.unitree.subcommands.map.replay_marker",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.agents.agent": "dimos-agents",
    "dimos.agents.mcp.mcp_server": "dimos-agents",
    "dimos.agents.ollama_agent": "dimos-agents",
    "dimos.agents.skills.navigation": "dimos-agents",
    "dimos.agents.skills.observe_skill": "dimos-agents",
    "dimos.agents.skills.person_follow": "dimos-agents",
    "dimos.agents.skills.speak_skill": "dimos-agents",
    "dimos.agents.testing.vlm_stream_tester": "dimos-agents",
    "dimos.agents.typesafe.navigation": "dimos-agents",
    "dimos.agents.vlm_agent": "dimos-agents",
    "dimos.agents.voice_input": "dimos-agents",
    "dimos.control.tasks.pose_target_ik": "dimos-manipulation",
    "dimos.control.teleop_coordinator": "dimos-manipulation",
    "dimos.imitation.collection.episode_monitor": "dimos-imitation",
    "dimos.manipulation.manipulation_module": "dimos-manipulation",
    "dimos.manipulation.planning.groups.models": "dimos-manipulation",
    "dimos.manipulation.planning.kinematics.config": "dimos-manipulation",
    "dimos.manipulation.planning.spec.config": "dimos-manipulation",
    "dimos.manipulation.visualization.viser.config": "dimos-manipulation",
    "dimos.orchestration.orchestrator": "dimos-orchestration",
    "dimos.teleop.hosted.camera_mux": "dimos-teleop",
    "dimos.teleop.hosted.command_executor": "dimos-teleop",
    "dimos.teleop.hosted.hosted_stats": "dimos-teleop",
    "dimos.teleop.hosted.map_compress": "dimos-teleop",
    "dimos.teleop.hosted.robot_type": "dimos-teleop",
    "dimos.teleop.phone.phone_extensions": "dimos-teleop",
    "dimos.teleop.webxr.extensions": "dimos-teleop",
    "dimos.visualization.rerun.urdf_robot": "dimos-visualization",
    "dimos.visualization.rerun.websocket_server": "dimos-visualization",
    "dimos.web.cockpit": "dimos-web",
}
