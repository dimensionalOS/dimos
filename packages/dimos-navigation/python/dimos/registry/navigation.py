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

all_blueprints: dict[str, str] = {}


all_modules: dict[str, str] = {
    "april-tags": "dimos.navigation.apriltag.module.AprilTags",
    "dan-holonomic-tc": "dimos.navigation.experimental.dannav.holonomic_tc.module.DanHolonomicTC",
    "dan-local-planner": "dimos.navigation.experimental.dannav.local_planner.module.DanLocalPlanner",
    "episode-driver": "dimos.navigation.bench.driver.EpisodeDriver",
    "gsc-pgo": "dimos.navigation.gsc_pgo.module.GscPGO",
    "local-planner-native": "dimos.navigation.local_planner.native.LocalPlannerNative",
    "mls-planner-native": "dimos.navigation.global_planner.mls_planner.mls_planner_native.MLSPlannerNative",
    "movement-manager": "dimos.navigation.movement_manager.movement_manager.MovementManager",
    "patrolling-module": "dimos.navigation.experimental.patrolling.module.PatrollingModule",
    "pgo-voxel-mapper": "dimos.navigation.go2.loop_closure.module.PGOVoxelMapper",
    "replanning-a-star-planner": "dimos.navigation.go2.replanning_a_star.module.ReplanningAStarPlanner",
    "scan-context": "dimos.navigation.scan_context.module.ScanContext",
    "start-relay": "dimos.navigation.global_planner.mls_planner.start_relay.StartRelay",
    "trajectory-follower-native": "dimos.navigation.trajectory_follower.native.TrajectoryFollowerNative",
    "wavefront-frontier-explorer": "dimos.navigation.experimental.frontier_exploration.wavefront_frontier_goal_selector.WavefrontFrontierExplorer",
}


all_commands: dict[str, str] = {
    "nav-bench": "dimos.navigation.subcommands.nav_bench",
}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.cloud.data": "app",
    "dimos.perception.fiducial.marker_detection_stream_module": "dimos-perception",
    "dimos.perception.fiducial.marker_tf_module": "dimos-perception",
    "dimos.simulation.scenes.mjcf": "dimos-simulation",
    "dimos.simulation.scenes.procedural": "dimos-simulation",
    "dimos.simulation.sensors.mujoco_raycaster": "dimos-simulation",
    "dimos.simulation.sim_world.body": "dimos-simulation",
    "dimos.simulation.sim_world.world": "dimos-simulation",
    "dimos.simulation.sim_world.world_spec": "dimos-simulation",
}
