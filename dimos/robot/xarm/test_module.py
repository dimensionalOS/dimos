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

import pytest

from dimos.hardware.hardware_module import hardware_frame_ids
from dimos.robot.xarm.module import XArm6, XArm6Config, XArm7, XArm7Config

_RUST_CONFIG = (
    Path(__file__).parents[3] / "packages" / "xarm" / "crates" / "xarm" / "src" / "config.rs"
)


def _rust_fields() -> set[str]:
    struct = _RUST_CONFIG.read_text().split("struct Config {", 1)[1].split("}", 1)[0]
    return {
        line.split(":")[0].strip().removeprefix("pub ")
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("//", "#"))
    }


@pytest.mark.parametrize(("module", "config_class"), [(XArm6, XArm6Config), (XArm7, XArm7Config)])
def test_launch_config_is_the_rust_config(
    module: type[XArm6 | XArm7], config_class: type[XArm6Config | XArm7Config]
) -> None:
    config = config_class(ip="192.168.1.185")
    # The launch line leaves out what the tf and hardware sections carry.
    wire = {
        k: v for k, v in config.to_config_dict().items() if k not in module._launch_section_fields()
    }
    assert set(wire) == _rust_fields()


@pytest.mark.parametrize("config", [XArm6Config, XArm7Config])
def test_joint_names_sit_beside_link_base(config: type[XArm6Config | XArm7Config]) -> None:
    # The Rust module names joint1 "<link_base's frame id minus link_base>joint1", so link_base must end in it.
    loaded = config(ip="192.168.1.185")
    frames = hardware_frame_ids(loaded.usd, loaded.tf_frames_local, "arm")
    assert frames["link_base"] == "arm/link_base"
