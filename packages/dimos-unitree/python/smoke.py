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

"""Smoke test of an installed dimos-unitree.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from importlib.metadata import version
from pathlib import Path
import re
import subprocess
import sys

import cv2

from dimos.robot.get_all_blueprints import get_blueprint_by_name

DIMOS = Path(sys.executable).with_name("dimos")
# What a user gets after `pip install dimos-unitree`.
DEFAULT_BLUEPRINTS = ("unitree-go2-basic", "unitree-go2")

if __name__ == "__main__":
    # The SDK of Unitree asks for opencv-python, which installs the same files as the contrib
    # build that dimos-core requires. This package caps it, so the two are the same OpenCV.
    # In a fresh environment pip installs the contrib build last, and only that one has the
    # CSRT tracker.
    plain, contrib = version("opencv-python"), version("opencv-contrib-python")
    assert plain.split(".")[0] == contrib.split(".")[0], (plain, contrib)
    assert hasattr(cv2, "legacy"), f"cv2 {cv2.__version__} at {cv2.__file__} has no cv2.legacy"
    cv2.legacy.TrackerCSRT_create()

    for name in DEFAULT_BLUEPRINTS:
        get_blueprint_by_name(name)

    # A heavier blueprint needs more packages. The error names the first one.
    agentic = subprocess.run(
        [DIMOS, "--viewer", "none", "run", "unitree-go2-agentic"], capture_output=True, text=True
    )
    output = agentic.stdout + agentic.stderr
    assert agentic.returncode != 0
    missing = re.search(r"blueprint unitree-go2-agentic needs (dimos-\w+): pip install \1", output)
    assert missing, output
    print(f"{', '.join(DEFAULT_BLUEPRINTS)} load, unitree-go2-agentic needs {missing.group(1)}")
