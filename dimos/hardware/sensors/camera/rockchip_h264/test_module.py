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

"""The python config and ports agree with the rust struct and registry."""

import json
from pathlib import Path
import sys

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from pydantic import ValidationError
import pytest

# Its config checks its frames against its USD.
pytest.importorskip("pxr")

from dimos.core.native_module import NativeModuleConfig
from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.hardware.sensors.camera.rockchip_h264.module import (
    RockchipH264Cameras,
    RockchipH264CamerasConfig,
)

_RUST = Path(__file__).parent / "rust"


def _config_fields() -> set[str]:
    # A HardwareModule's USD and frames cross in the launch's tf and hardware sections, not its config.
    return (
        set(RockchipH264CamerasConfig.model_fields)
        - set(NativeModuleConfig.model_fields)
        - set(HardwareModuleConfig.model_fields)
    )


def test_config_dict_is_the_camera_config() -> None:
    config = RockchipH264CamerasConfig().to_config_dict()
    launched = RockchipH264Cameras._launch_section_fields()
    wire = json.loads(json.dumps({k: v for k, v in config.items() if k not in launched}))
    assert set(wire) == _config_fields()
    assert wire["front_device"] == "/dev/video0"
    assert wire["rear_device"] == "/dev/video2"
    assert wire["encoder"] == "rust"
    assert wire["deskew"] is False
    assert wire["deskew_balance"] == 0.5
    assert wire["distortion_coefficients"] == [0.0, 0.0, 0.0, 0.0, 0.0]


def test_rust_struct_has_every_config_key() -> None:
    src = (_RUST / "src" / "module.rs").read_text()
    struct = src.split("pub struct Config {", 1)[1].split("}", 1)[0]
    declared = {
        line.split(":")[0].strip()
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("//", "#"))
    }
    assert declared == _config_fields()


def test_ports_match_registry() -> None:
    ports = {
        name
        for name, hint in RockchipH264Cameras.__annotations__.items()
        if "Out[" in str(hint) or "In[" in str(hint)
    }
    manifest = tomllib.loads((_RUST / "Cargo.toml").read_text())
    registry = manifest["package"]["metadata"]["dimos"]["module"]["rockchip_h264_cameras"]
    assert set(registry["outputs"]) | set(registry.get("inputs", {})) == ports


def test_frame_id_is_refused() -> None:
    with pytest.raises(ValidationError, match="tf_frames_local"):
        RockchipH264CamerasConfig(frame_id="front_camera_optical")
