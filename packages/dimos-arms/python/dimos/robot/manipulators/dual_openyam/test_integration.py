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

from io import BytesIO
import platform
import sys

import pytest

# dimos-manipulation leaves yourdfpy out on Linux ARM because embreex has no wheel.
if sys.platform == "linux" and platform.machine() == "aarch64":
    pytest.importorskip(
        "yourdfpy", reason="yourdfpy is unavailable in the Linux ARM test environment"
    )
from yourdfpy import URDF  # type: ignore[import-untyped]

from dimos.manipulation.planning.utils.mesh_utils import prepare_urdf_for_drake
from dimos.robot.manipulators.dual_openyam.config import dual_openyam_model_config

pytestmark = pytest.mark.self_hosted


def test_authoritative_arm_only_model_prepares_for_viser() -> None:
    config = dual_openyam_model_config()
    prepared = prepare_urdf_for_drake(
        config.model.load(),
        convert_meshes=config.auto_convert_meshes,
    )
    model = URDF.load(
        BytesIO(prepared.xml.encode()),
        mesh_dir=str(prepared.source_path.parent),
        build_scene_graph=True,
        build_collision_scene_graph=True,
        load_meshes=True,
        load_collision_meshes=True,
    )
    assert {
        "left_grasp_frame",
        "right_grasp_frame",
        "left_tip_left",
        "left_tip_right",
        "right_tip_left",
        "right_tip_right",
    } <= set(model.link_map)
