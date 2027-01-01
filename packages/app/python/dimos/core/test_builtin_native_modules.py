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

"""The native modules of every package: which build an install runs and where each one builds.

These tests import the modules of several packages, so they belong to the application.
"""

import importlib
from pathlib import Path

import pytest
from pytest_mock import MockerFixture

from dimos.core.testing import make_prebuilt
from dimos.hardware.sensors.camera.v4l2 import module as v4l2
from dimos.mapping.dim_slam import dim_slam
from dimos.perception.depth2depth_cloud import module as depth2depth_cloud


@pytest.mark.parametrize(
    ("release", "depth", "camera"),
    # r38 (JetPack 7.0 and 7.1) matches neither hardware build, so it runs the defaults.
    [(36, ".tensorrt", ".l4t-r36"), (38, "", ""), (39, "", ".l4t-r39")],
)
def test_install_runs_the_shipped_variant_of_a_module(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, release: int, depth: str, camera: str
) -> None:
    # Each of these asks for another build on some machines. Here the machine is a Jetson.
    monkeypatch.delenv("DIMOS_NATIVE_DIR", raising=False)
    monkeypatch.setattr(dim_slam, "sdk_variant", lambda: "thor")
    monkeypatch.setattr(depth2depth_cloud, "l4t_release", lambda: release)
    monkeypatch.setattr(v4l2, "l4t_release", lambda: release)
    configs = {
        "dim_slam": lambda: dim_slam.DimSlamConfig(camera_mode="stereo"),
        "depth2depth_cloud": depth2depth_cloud.Depth2DepthCloudConfig,
        "v4l2_camera": v4l2.V4L2CameraConfig,
    }
    defaults = [type(make()).model_fields["build_command"].default for make in configs.values()]
    assert [make().build_command for make in configs.values()] == [
        f"{defaults[0]}.thor",
        f"{defaults[1]}{depth}",
        f"{defaults[2]}{camera}",
    ]

    monkeypatch.setenv("DIMOS_NATIVE_DIR", str(tmp_path))
    for name, make in configs.items():
        exe = make_prebuilt(tmp_path, name)
        config = make()
        assert config.build_command == type(config).model_fields["build_command"].default
        assert config.resolve_paths() == (str(exe.parent), str(exe))


@pytest.mark.parametrize(
    "module_path,class_name,executable",
    [
        (
            "dimos.hardware.sensors.lidar.livox.module",
            "Mid360",
            "packages/dimos-hardware/crates/dimos-livox/result/bin/mid360_native",
        ),
        (
            "dimos.hardware.sensors.lidar.pointlio.module",
            "PointLio",
            "packages/dimos-hardware/crates/dimos-pointlio/result/bin/pointlio_native",
        ),
        (
            "dimos.hardware.sensors.lidar.virtual_mid360.module",
            "VirtualMid360",
            "packages/dimos-hardware/crates/dimos-virtual-mid360/result/bin/virtual_mid360",
        ),
        (
            "dimos.mapping.ray_tracing.module",
            "RayTracingVoxelMap",
            "packages/dimos-mapping/crates/dimos-voxel-ray-tracing/result/bin/voxel_ray_tracing",
        ),
        (
            "dimos.navigation.global_planner.mls_planner.mls_planner_native",
            "MLSPlannerNative",
            "packages/dimos-navigation/crates/dimos-mls-planner/result/bin/mls_planner",
        ),
        (
            "dimos.hardware.sensors.camera.v4l2.module",
            "V4L2Camera",
            "packages/dimos-hardware/crates/dimos-v4l2-camera/result/bin/v4l2_camera",
        ),
        (
            "dimos.simulation.habitat.connection",
            "HabitatConnection",
            "target/habitat/habitat-native",
        ),
    ],
)
def test_builtin_build_outputs_use_shared_checkout(
    module_path: str, class_name: str, executable: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    mocker.patch("dimos.core.native_module.get_project_root", return_value=tmp_path)
    module_class = getattr(importlib.import_module(module_path), class_name)
    options = (
        {"setup_network": False, "pcap": "capture.pcap", "host_ip": "192.168.1.5"}
        if class_name == "VirtualMid360"
        else {}
    )
    module = module_class(**options)
    try:
        module.config.model_validate(module.config.model_dump())
        mocker.patch.object(module, "_maybe_build")
        module._prepare_native()
        assert Path(module._cwd).is_relative_to(tmp_path)
        assert Path(module._executable).resolve() == tmp_path / executable
        if class_name == "HabitatConnection":
            scene = Path(module._cwd) / module.config.scene_dataset_config
            assert scene.resolve().is_relative_to(tmp_path / "target/habitat/data")
    finally:
        module.stop()
    external = module_class(
        **options,
        source_dir=None,
        build_command=None,
        executable="/provided/bin/native",
    )
    try:
        assert external._cwd == "/provided/bin"
        assert external.config.executable == "/provided/bin/native"
    finally:
        external.stop()
