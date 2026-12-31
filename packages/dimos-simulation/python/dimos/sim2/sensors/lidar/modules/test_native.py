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

"""The sim2_lidar binary as Sim2LidarNative launches it: WorldStates in over LCM, the Python LidarSweep's cloud out, on the parity case of dimos-sim2-lidar's tests/fixtures."""

import json
import os
from pathlib import Path
import subprocess
import time

import lcm as lcm_module
import numpy as np
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.lidar.modules.native import Sim2LidarNativeConfig
from dimos.sim2.state import unix_time

pytestmark = pytest.mark.native_e2e

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-simulation/crates/dimos-sim2-lidar"
FIXTURES = CRATE / "tests/fixtures"
# How long the binary may take to start and cast its first sweep before the test fails (a guard, not a measurement).
DEADLINE_S = 60.0


def _binary() -> Path:
    binary = CRATE / Sim2LidarNativeConfig.model_fields["executable"].default
    if not binary.exists():
        pytest.fail(
            f"{binary} missing; run: (cd {CRATE} && nix build -L -f ../../../../native/rust dimos-sim2-lidar)"
        )
    return binary


def test_the_native_module_publishes_the_python_sweep(tmp_path: Path) -> None:
    case = json.loads((FIXTURES / "parity_case.json").read_text())
    template = WorldState.lcm_decode((FIXTURES / "parity_state.lcm").read_bytes())
    python = PointCloud2.lcm_decode((FIXTURES / "parity_python_cloud.lcm").read_bytes())
    exported = json.loads((FIXTURES / "parity_scene.json").read_text())["excluded_bodies"]
    config = Sim2LidarNativeConfig(
        lidar_frame=case["frame_id"],
        scan_hz=case["scan_hz"],
        motion_hz=case["motion_hz"],
        min_range=case["min_range"],
        max_range=case["max_range"],
        keep_every=case["keep_every"],
        sim_step_ns=case["step_ns"],
        scene_cache=str(FIXTURES / "parity_scene.json"),
        excluded_bodies=tuple(exported),
    )
    world_topic, lidar_topic = f"/{tmp_path.name}_world", f"/{tmp_path.name}_lidar"
    blob = {
        "topics": {
            "world": f"{world_topic}#world_msgs.WorldState",
            "lidar": f"{lidar_topic}#sensor_msgs.PointCloud2",
            "pointcloud": f"/{tmp_path.name}_truth#sensor_msgs.PointCloud2",
        },
        "config": config.to_config_dict(),
    }
    clouds: list[bytes] = []
    lc = lcm_module.LCM()
    subscription = lc.subscribe(
        f"{lidar_topic}#sensor_msgs.PointCloud2", lambda _ch, data: clouds.append(data)
    )
    stderr = tmp_path / "sim2_lidar.stderr"
    with stderr.open("wb") as log:
        process = subprocess.Popen(
            [str(_binary())],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=log,
            env={**os.environ, "DIMOS_TRANSPORT": "lcm"},
        )
    try:
        assert process.stdin is not None
        process.stdin.write(json.dumps(blob).encode() + b"\n")
        process.stdin.flush()
        # A static world, stepped: packets sent before the binary subscribes are simply missed, and a later sweep of the same pose is the same cloud.
        end = time.monotonic() + DEADLINE_S
        sequence = 0
        while not clouds:
            if process.poll() is not None:
                pytest.fail(
                    f"sim2_lidar exited {process.returncode}:\n{stderr.read_text()[-3000:]}"
                )
            if time.monotonic() > end:
                pytest.fail(f"no cloud within {DEADLINE_S}s:\n{stderr.read_text()[-3000:]}")
            state = WorldState.lcm_decode(template.lcm_encode())
            state.sequence = sequence
            state.timestamp = unix_time(case["wall_start_ns"] + sequence * case["step_ns"])
            lc.publish(f"{world_topic}#world_msgs.WorldState", state.lcm_encode())
            sequence += 1
            lc.handle_timeout(1)
    finally:
        lc.unsubscribe(subscription)
        process.terminate()
        process.wait(timeout=10)

    native = PointCloud2.lcm_decode(clouds[0])
    assert native.header.frame_id == python.header.frame_id
    assert native.width == python.width and native.point_step == python.point_step
    assert [(f.name, f.offset, f.datatype) for f in native.fields] == [
        (f.name, f.offset, f.datatype) for f in python.fields
    ]
    step = native.point_step
    native_rows = np.frombuffer(bytes(native.data), np.uint8).reshape(-1, step)
    python_rows = np.frombuffer(bytes(python.data), np.uint8).reshape(-1, step)
    np.testing.assert_allclose(
        native_rows[:, :12].copy().view("<f4"), python_rows[:, :12].copy().view("<f4"), atol=1e-4
    )
    # offset_time, tag and line are exact; the stamp is the sweep's, which may be a later one.
    np.testing.assert_array_equal(native_rows[:, 16:], python_rows[:, 16:])
