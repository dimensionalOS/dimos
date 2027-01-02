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
    "demo-faults": "dimos.core.blueprints.demo_faults:demo_faults",
    "replay": "dimos.memory.blueprints:replay",
}


all_modules: dict[str, str] = {
    "memory-module": "dimos.memory.module.MemoryModule",
    "recorder": "dimos.memory.module.Recorder",
    "replay-module": "dimos.memory.replay_module.ReplayModule",
    "rust-recorder": "dimos.experimental.memory.rust_recorder.RustRecorder",
    "static-tf-publisher": "dimos.protocol.tf.static_tf_publisher.StaticTfPublisher",
    "urdf-manager": "dimos.robot.urdf_manager.UrdfManager",
}


all_commands: dict[str, str] = {}


# A module of a package that this one does not require, and that package.
optional_imports: dict[str, str] = {
    "dimos.mapping.experimental.mesh": "dimos-mapping",
    "dimos.mapping.occupancy.inflation": "dimos-contracts",
    "dimos.mapping.pointclouds.occupancy": "dimos-mapping",
    "dimos.memory.camera_index": "dimos-models",
    "dimos.memory.semantic_search": "dimos-models",
    "dimos.models.embedding.base": "dimos-models",
    "dimos.robot.unitree.go2.dds.codec": "dimos-unitree",
    "dimos.robot.unitree.go2.dds.store": "dimos-unitree",
    "dimos.visualization.rerun.bridge": "dimos-visualization",
    "dimos.visualization.rerun.websocket_server": "dimos-visualization",
    "dimos.web.relay_bridge.relay_bridge_module": "dimos-web",
    "dimos.web.relay_bridge.topic_descriptors": "dimos-web",
    "dimos.web.websocket_vis.websocket_vis_module": "dimos-web",
}
