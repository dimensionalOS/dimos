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
# Run `pytest dimos/robot/test_all_blueprints_generation.py` to regenerate.

all_blueprints: dict[str, str] = {
    "demo-mcp-stress-test": "dimos.core.demos.stress_test_blueprint:demo_mcp_stress_test",
    "replay": "dimos.memory.blueprints:replay",
}


all_modules: dict[str, str] = {
    "memory-module": "dimos.memory.module.MemoryModule",
    "orchestrator": "dimos.orchestration.orchestrator.Orchestrator",
    "recorder": "dimos.memory.module.Recorder",
    "replay-module": "dimos.memory.replay_module.ReplayModule",
    "rust-recorder": "dimos.experimental.memory.rust_recorder.RustRecorder",
    "static-tf-publisher": "dimos.protocol.tf.static_tf_publisher.StaticTfPublisher",
    "urdf-manager": "dimos.robot.urdf_manager.UrdfManager",
}
