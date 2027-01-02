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
    "autoresearch-metal-sim": "dimos.autoresearch.blueprints.autoresearch:autoresearch_metal_sim",
    "coordinator-flowbase-keyboard-teleop": "dimos.robot.flowbase.blueprints.flowbase_keyboard_teleop:coordinator_flowbase_keyboard_teleop",
    "demo-agent-camera": "dimos.agents.blueprints.demo_agent_camera:demo_agent_camera",
    "demo-dim-slam-realsense": "dimos.mapping.dim_slam.demo_dim_slam_realsense:demo_dim_slam_realsense",
    "demo-osm": "dimos.mapping.osm.demo_osm:demo_osm",
    "desk-marker-tf": "dimos.perception.fiducial.blueprints.desk_marker_tf:desk_marker_tf",
    "habitat-nav": "dimos.simulation.habitat.blueprints:habitat_nav",
    "habitat-raycaster": "dimos.simulation.habitat.blueprints:habitat_raycaster",
    "habitat-teleop": "dimos.simulation.habitat.blueprints:habitat_teleop",
    "habitat-typesafe": "dimos.simulation.habitat.blueprints:habitat_typesafe",
    "habitat-voxel": "dimos.simulation.habitat.blueprints:habitat_voxel",
    "m20-graph-agent": "dimos.agents.blueprints.m20_graph_agent:m20_graph_agent",
    "spot": "dimos.experimental.robot.bosdyn.spot.blueprints.spot:spot",
    "spot-record": "dimos.experimental.robot.bosdyn.spot.blueprints.spot_record:spot_record",
    "spot-replay": "dimos.experimental.robot.bosdyn.spot.blueprints.spot_replay:spot_replay",
    "xarm-feed": "dimos.perception.localize.demo_blueprints.xarm_feed:xarm_feed",
    "xarm-localize-live": "dimos.perception.localize.demo_blueprints.xarm_localize_live:xarm_localize_live",
    "xarm6-worldbelief": "dimos.experimental.world_belief.xarm6_blueprint:xarm6_worldbelief",
}


all_modules: dict[str, str] = {
    "autoresearch-module": "dimos.autoresearch.mujoco.modules.module.AutoresearchModule",
    "depth-camera-feed": "dimos.perception.localize.demo_blueprints.xarm_feed.DepthCameraFeed",
    "desk-static-tf-module": "dimos.perception.fiducial.blueprints.desk_marker_tf.DeskStaticTfModule",
    "eval-module": "dimos.evals.module.EvalModule",
    "security-module": "dimos.experimental.security_demo.security_module.SecurityModule",
    "spot-high-level": "dimos.experimental.robot.bosdyn.spot.effectors.high_level.SpotHighLevel",
    "spot-recorder": "dimos.experimental.robot.bosdyn.spot.recorder.SpotRecorder",
    "truth-scene-module": "dimos.autoresearch.mujoco.modules.truth_scene.TruthSceneModule",
    "world-belief-module": "dimos.experimental.world_belief.worldbelief_module.WorldBeliefModule",
    "world-belief-recorder": "dimos.experimental.world_belief.worldbelief_recorder.WorldBeliefRecorder",
}


all_commands: dict[str, str] = {
    "autoresearch": "dimos.autoresearch.subcommands.autoresearch",
    "data": "dimos.cloud.subcommands.data",
    "evals": "dimos.evals.subcommands.evals",
    "login": "dimos.cloud.subcommands.login",
    "logout": "dimos.cloud.subcommands.logout",
    "whoami": "dimos.cloud.subcommands.whoami",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {}
