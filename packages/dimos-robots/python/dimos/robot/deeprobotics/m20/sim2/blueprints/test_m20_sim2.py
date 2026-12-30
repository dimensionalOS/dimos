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

"""What m20-sim2's voxel map publishes, and who reads it; what its build step builds."""

import json
import os
import sys

import pytest

pytest.importorskip("onnxruntime")

from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2 import m20_sim2
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers import usdcam


def test_nothing_reads_a_global_map():
    blueprint = m20_sim2.solidify()
    atoms = blueprint.active_blueprints
    readers = [
        atom.module
        for atom in atoms
        for stream in atom.streams
        if stream.name == "global_map"
        and stream.direction == "in"
        and blueprint.remapping_map.get((atom.name, "global_map"), "global_map") == "global_map"
    ]
    assert readers == []


def test_its_planner_plans_on_the_voxel_maps_local_map():
    blueprint = m20_sim2.solidify()
    (planner,) = [atom for atom in blueprint.active_blueprints if atom.module is MLSPlannerNative]
    assert blueprint.remapping_map.get((planner.name, "local_map"), "local_map") == "local_map"


def test_its_build_step_builds_the_usdcam_worker_before_any_camera_starts(tmp_path, monkeypatch):
    """What ``dimos --build-native run m20-sim2`` builds before start includes usdcam's worker, not left to the cameras' first load."""
    blueprint = m20_sim2.solidify(choices={"RobotCameras": "on", "CameraRenderer": "usdcam"})
    (atom,) = [
        atom for atom in blueprint.active_blueprints if issubclass(atom.module, CameraRenderModule)
    ]
    # A cargo that logs each build and reports the worker it built, so nothing is compiled here.
    built = tmp_path / "sim2_usdcam"
    artifact = {
        "reason": "compiler-artifact",
        "target": {"name": "sim2_usdcam"},
        "executable": str(built),
    }
    cargo = tmp_path / "cargo"
    cargo.write_text(
        f"#!{sys.executable}\nimport sys\nopen({str(tmp_path / 'builds')!r}, 'a').write(' '.join(sys.argv[1:]) + '\\n')\nprint({json.dumps(artifact)!r})\n"
    )
    cargo.chmod(0o755)
    monkeypatch.setenv("PATH", f"{tmp_path}{os.pathsep}{os.environ['PATH']}")
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    usdcam._built_worker.cache_clear()
    module = atom.module(**atom.kwargs)
    try:
        module.build()
        assert "dimos-sim2-usdcam" in (tmp_path / "builds").read_text()
        # The cameras' load then starts the worker the build step built, building nothing again.
        assert atom.kwargs["renderer"]().build() == str(built)
        assert len((tmp_path / "builds").read_text().splitlines()) == 1
    finally:
        module.stop()
        usdcam._built_worker.cache_clear()
