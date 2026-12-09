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

from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall
from dimos.evals.environments.robolab import RoboLabEnvironment
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState


def environment() -> RoboLabEnvironment:
    return RoboLabEnvironment(blueprint=["droid-robolab-sim"], task="BananaInBowlTask")


def test_launch_flags() -> None:
    proc = DimosCliCall()
    environment().configure_launch(proc)

    assert proc.simulator == "robolab"
    assert proc.global_args == [
        "--record-topics",
        "color_image,camera_info,coordinator_joint_state,tf",
    ]


def test_ready_needs_fresh_camera_and_joint_state(tmp_path: Path) -> None:
    env = environment()
    with MemoryStore() as store:
        with pytest.raises(TimeoutError, match="color_image"):
            env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 0.3)
        now = time.time()
        store.stream("color_image", Image).append(
            Image(data=np.zeros((1, 1, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
        )
        store.stream("coordinator_joint_state", JointState).append(
            JointState(ts=now, name=["j1"], position=[0.0], velocity=[0.0])
        )

        assert env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 2.0) == {}


def test_ready_stops_at_once_when_robolab_has_exited(tmp_path: Path) -> None:
    env = environment()
    env._runner = subprocess.Popen([sys.executable, "-c", "pass"])
    env._runner.wait(timeout=30.0)
    started = time.monotonic()

    with MemoryStore() as store, pytest.raises(RuntimeError, match="exited early"):
        env.prepare_recording(store, tmp_path / "memory.db", time.monotonic() + 30.0)

    assert time.monotonic() - started < 5.0
