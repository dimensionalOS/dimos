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

"""Sim2LidarNative's config from a LidarConfig, and the sim2_lidar binary as Sim2LidarNative launches it: WorldStates in over LCM, the parity case's reference cloud (dimos-sim2-lidar's tests/fixtures) out."""

import json
import os
from pathlib import Path
import subprocess
import time

import lcm as lcm_module
import numpy as np
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.hardware.hardware_module import Mount
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Bool import Bool
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.mid360 import Mid360Returns, Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarDevice
from dimos.sim2.sensors.lidar.modules.native import (
    Sim2LidarNative,
    Sim2LidarNativeConfig,
    inert_response,
    lidar_fields,
    native_lidar,
)
from dimos.sim2.state import unix_time
from dimos.simulation.sensors.airy.lidar import RETURNS as AIRY_RETURNS
from dimos.utils.data import LfsPath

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


def _config(sensor: LidarConfig) -> Sim2LidarNativeConfig:
    return Sim2LidarNativeConfig(lidar_frame=sensor.frame_id, **lidar_fields(sensor))


def test_a_lidar_with_no_response_casts_the_uniform_pattern_with_only_its_range_noise() -> None:
    config = _config(LidarConfig("lidar", range_std=0.01, max_range=12.0))
    assert config.pattern == "uniform"
    assert config.uniform_rays_per_scan == 720
    assert (config.noise_floor_m, config.noise_per_m, config.incidence_exponent) == (0.01, 0.0, 0.0)
    assert config.incidence_p_return == (1.0,)
    # Reflectivity scaling is off: every target is seen out to max_range.
    assert config.reference_range_m == config.max_range == 12.0
    assert config.reference_reflectivity == config.default_reflectivity


def test_the_airy_pattern_keeps_its_every_nth_step_and_its_return_model_bounds_the_ranges() -> None:
    sensor = LidarConfig(
        "airy",
        pattern=lambda: AiryScan(3),
        min_range=0.01,
        max_range=500.0,
        response=AiryReturns,
        publish_truth=False,
    )
    config = _config(sensor)
    assert (config.pattern, config.keep_every) == ("airy", 3)
    assert config.min_range == AIRY_RETURNS.blind_range
    assert config.max_range == AIRY_RETURNS.max_range
    assert config.noise_per_m == AIRY_RETURNS.noise_per_m
    assert config.publish_truth is False


def test_the_mid360_pattern_sends_its_fitted_harmonics() -> None:
    calibration = LfsPath("ffcf65673d32a4bdaa42db93e4de67bf/mid360_pattern/fourier.npz")
    sensor = LidarConfig(
        "mid360", pattern=lambda: Mid360Scan(calibration, downsample=10), response=Mid360Returns
    )
    config = _config(sensor)
    assert (config.pattern, config.keep_every) == ("mid360", 10)
    harmonics = len(config.mid360_fast_orders)
    assert harmonics == len(config.mid360_slow_orders) > 0
    # The four channels' x, y, z, a complex coefficient each.
    assert len(config.mid360_coefs_re) == len(config.mid360_coefs_im) == 12 * harmonics


@pytest.mark.native_e2e
def test_the_native_module_publishes_the_reference_sweep(tmp_path: Path) -> None:
    case = json.loads((FIXTURES / "parity_case.json").read_text())
    template = WorldState.lcm_decode((FIXTURES / "parity_state.lcm").read_bytes())
    reference = PointCloud2.lcm_decode((FIXTURES / "parity_python_cloud.lcm").read_bytes())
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
        **inert_response(0.0, case["max_range"]),
    )
    world_topic, lidar_topic = f"/{tmp_path.name}_world", f"/{tmp_path.name}_lidar"
    blob = {
        "topics": {
            "world": f"{world_topic}#world_msgs.WorldState",
            "lidar": f"{lidar_topic}#sensor_msgs.PointCloud2",
            "pointcloud": f"/{tmp_path.name}_truth#sensor_msgs.PointCloud2",
            "lidar_loaded": f"/{tmp_path.name}_loaded#std_msgs.Bool",
        },
        "config": config.to_config_dict(),
    }
    clouds: list[bytes] = []
    lc = lcm_module.LCM()
    subscription = lc.subscribe(
        f"{lidar_topic}#sensor_msgs.PointCloud2", lambda _ch, data: clouds.append(data)
    )
    loaded: list[bool] = []
    loaded_subscription = lc.subscribe(
        f"/{tmp_path.name}_loaded#std_msgs.Bool",
        lambda _ch, data: loaded.append(Bool.lcm_decode(data).data),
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
        while not (clouds and loaded):
            if process.poll() is not None:
                pytest.fail(
                    f"sim2_lidar exited {process.returncode}:\n{stderr.read_text()[-3000:]}"
                )
            if time.monotonic() > end:
                pytest.fail(
                    f"no cloud and loaded flag within {DEADLINE_S}s:\n{stderr.read_text()[-3000:]}"
                )
            state = WorldState.lcm_decode(template.lcm_encode())
            state.sequence = sequence
            state.timestamp = unix_time(case["wall_start_ns"] + sequence * case["step_ns"])
            lc.publish(f"{world_topic}#world_msgs.WorldState", state.lcm_encode())
            sequence += 1
            lc.handle_timeout(1)
    finally:
        lc.unsubscribe(subscription)
        lc.unsubscribe(loaded_subscription)
        process.terminate()
        process.wait()

    # Sent once, when setup has loaded the scene cache, so the world can start.
    assert loaded == [True]
    native = PointCloud2.lcm_decode(clouds[0])
    assert native.header.frame_id == reference.header.frame_id
    assert native.width == reference.width and native.point_step == reference.point_step
    assert [(f.name, f.offset, f.datatype) for f in native.fields] == [
        (f.name, f.offset, f.datatype) for f in reference.fields
    ]
    step = native.point_step
    native_rows = np.frombuffer(bytes(native.data), np.uint8).reshape(-1, step)
    reference_rows = np.frombuffer(bytes(reference.data), np.uint8).reshape(-1, step)
    np.testing.assert_allclose(
        native_rows[:, :12].copy().view("<f4"), reference_rows[:, :12].copy().view("<f4"), atol=1e-4
    )
    # offset_time, tag and line are exact; the stamp is the sweep's, which may be a later one.
    np.testing.assert_array_equal(native_rows[:, 16:], reference_rows[:, 16:])


def test_a_pattern_the_native_lidar_cannot_cast_is_refused() -> None:
    with pytest.raises(TypeError, match="casts no object pattern"):
        lidar_fields(LidarConfig("lidar", pattern=object))


def test_a_native_lidar_casts_from_its_own_frame_on_the_world_observations() -> None:
    pytest.importorskip("pxr")
    blueprint = native_lidar(
        Mount(frame="room/spawn", name="spawn"), LidarConfig("lidar", max_range=12.0), seed=7
    )
    atoms = {atom.module: atom for atom in blueprint.blueprints}
    assert set(atoms) == {SimLidarDevice, Sim2LidarNative}
    caster = atoms[Sim2LidarNative]
    assert caster.instance_name == "spawn/lidar_caster"
    # The caster's frame is the device's lidar frame, as tf names it under the mount.
    assert caster.kwargs["lidar_frame"] == "spawn/lidar/lidar"
    assert (caster.kwargs["seed"], caster.kwargs["max_range"]) == (7, 12.0)
    assert blueprint.remapping_map[("spawn/lidar_caster", "world")] == "observations"
