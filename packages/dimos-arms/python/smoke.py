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

"""Smoke test of an installed dimos-arms.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path
import re
import subprocess
import sys
import time

from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.get_all_blueprints import get_blueprint_by_name

DIMOS = Path(sys.executable).with_name("dimos")
JOINTS = [f"arm/joint{number}" for number in range(1, 8)]

if __name__ == "__main__":
    # The control loop on an arm without hardware. It publishes the state of the seven joints.
    states: list[JointState] = []
    coordinator = ModuleCoordinator.build(get_blueprint_by_name("coordinator-mock"))
    try:
        published = coordinator.transports["coordinator_joint_state", JointState]
        published.subscribe(states.append)
        time.sleep(1)
    finally:
        coordinator.stop()
    print(f"{len(states)} joint states in a second")
    assert len(states) > 50
    assert states[-1].name == JOINTS

    # A blueprint that records demonstrations needs more packages. The error names the first.
    collect = subprocess.run(
        [DIMOS, "--viewer", "none", "run", "learning-collect-webxr-xarm7"],
        capture_output=True,
        text=True,
    )
    output = collect.stdout + collect.stderr
    assert collect.returncode != 0
    missing = re.search(
        r"blueprint learning-collect-webxr-xarm7 needs (dimos-\w+): pip install \1", output
    )
    assert missing, output
    print(f"learning-collect-webxr-xarm7 needs {missing.group(1)}")
