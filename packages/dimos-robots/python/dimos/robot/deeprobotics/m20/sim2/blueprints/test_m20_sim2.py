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
import shlex

import pytest

pytest.importorskip("onnxruntime")

from dimos.navigation.global_planner.mls_planner.mls_planner_native import MLSPlannerNative
from dimos.robot.deeprobotics.m20.sim2.blueprints.m20_sim2 import m20_sim2
from dimos.sim2.sensors.camera.modules.render_module import CameraRenderModule
from dimos.sim2.sensors.camera.renderers import usdcam
from dimos.sim2.sensors.camera.renderers.usdcam import UsdcamRenderer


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


def test_its_build_step_builds_the_usdcam_worker_before_any_camera_starts(mocker, monkeypatch):
    """What ``dimos --build-native run m20-sim2`` builds before start includes usdcam's worker, not left to the cameras' first load."""
    blueprint = m20_sim2.solidify(choices={"RobotCameras": "on", "CameraRenderer": "usdcam"})
    (atom,) = [
        atom for atom in blueprint.active_blueprints if issubclass(atom.module, CameraRenderModule)
    ]
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    usdcam._built_worker.cache_clear()
    artifact = {
        "reason": "compiler-artifact",
        "target": {"name": usdcam._WORKER},
        "executable": "/built/sim2_usdcam",
    }
    run = mocker.patch.object(
        usdcam.subprocess, "run", return_value=mocker.Mock(stdout=json.dumps(artifact))
    )
    module = atom.module(**atom.kwargs)
    try:
        module.build()
        (call,) = run.call_args_list
        assert call.args[0] == shlex.split(UsdcamRenderer.build_command)
        # The cameras' load then starts the worker the build step built, compiling nothing.
        assert atom.kwargs["renderer"]()._executable() == "/built/sim2_usdcam"
        assert run.call_count == 1
    finally:
        module.stop()
        usdcam._built_worker.cache_clear()
