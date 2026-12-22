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

"""The python config and the rust struct agree field for field."""

import json
from pathlib import Path

from dimos.core.native_module import NativeModuleConfig
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCameraConfig

_RUST_SRC = Path(__file__).parent / "rust" / "src"


def _camera_fields() -> set[str]:
    own = set(RealSenseCameraConfig.model_fields) - set(NativeModuleConfig.model_fields)
    # The frame stem and its namespace are base fields that cross the wire too.
    return own | {"frame_id", "frame_id_prefix"}


def test_config_dict_is_the_camera_config() -> None:
    config = RealSenseCameraConfig(serial_number=None)
    wire = config.to_config_dict()
    assert set(wire) == _camera_fields()
    # Nones cross as nulls, never as missing keys.
    assert wire["serial_number"] is None
    assert wire["imu_info"]["gyro_noise_density"] == 2.0e-4
    json.dumps(wire)


def test_rust_struct_has_every_config_key() -> None:
    src = (_RUST_SRC / "main.rs").read_text()
    struct = src.split("struct Config {", 1)[1].split("}", 1)[0]
    declared = {line.split(":")[0].strip() for line in struct.splitlines() if ": " in line}
    assert declared == _camera_fields()


def test_realsense_stall_watchdog_reaps_wedged_subprocess(monkeypatch) -> None:
    import threading
    from dimos.hardware.sensors.camera.realsense import camera as rs_mod

    cam = rs_mod.RealSenseCamera.__new__(rs_mod.RealSenseCamera)
    cam._timeout_timestamps = rs_mod.deque()
    cam._stall_triggered = False
    cam._module_label = "RealSenseCamera(realsense_native)"
    called = threading.Event()
    force_flags: list[bool] = []

    def fake_end_process(*, force: bool = False) -> bool:
        force_flags.append(force)
        called.set()
        return True

    cam._end_process = fake_end_process  # type: ignore[method-assign]

    # Sparse transient timeouts spread >8s apart must not trigger termination.
    t = 100.0
    monkeypatch.setattr(rs_mod.time, "monotonic", lambda: t)
    for _ in range(4):
        cam._on_native_log("warning", "RealSense: no frames within 1s - retrying", {})
        t += 10.0
    assert not cam._stall_triggered
    assert not called.is_set()

    # 5 consecutive 1s timeouts within the window must force-terminate the wedged binary.
    for _ in range(rs_mod._MAX_CONSECUTIVE_FRAME_TIMEOUTS):
        cam._on_native_log("warning", "RealSense: no frames within 1s - retrying", {})
        t += 1.0
    assert cam._stall_triggered
    assert called.wait(timeout=2.0)
    assert force_flags == [True]
