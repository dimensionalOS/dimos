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

from pathlib import Path

from dimos.core.native_module import NativeModuleConfig
from dimos.robot.galaxea.r1pro.rust_stack.h264_camera.module import R1ProH264CameraConfig

_RUST = Path(__file__).parent / "rust" / "src" / "module.rs"


def test_rust_struct_has_every_config_key() -> None:
    struct = _RUST.read_text().split("pub struct Config {", 1)[1].split("}", 1)[0]
    declared = {
        line.split(":")[0].strip()
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("///", "#"))
    }
    own = set(R1ProH264CameraConfig.model_fields) - set(NativeModuleConfig.model_fields)
    assert declared == own | {"frame_id"}
    assert set(R1ProH264CameraConfig().to_config_dict()) == declared
