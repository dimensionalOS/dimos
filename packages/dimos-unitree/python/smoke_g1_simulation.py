# Copyright 2026-2027 Dimensional Inc.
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

"""Smoke test of an installed dimos-unitree with what its simulated G1 needs.

bin/check-packages runs it after `pip install 'dimos-unitree[onnx]' dimos-manipulation`, the
install that the README names for `dimos --simulation run unitree-g1`.
"""

from dimos.core.global_config import global_config
from dimos.robot.get_all_blueprints import get_blueprint_by_name

if __name__ == "__main__":
    # Set before the blueprint is imported: it picks the simulated stack by it.
    global_config.update(viewer="none", simulation="mujoco")
    get_blueprint_by_name("unitree-g1")
    print("unitree-g1 loads for MuJoCo")
