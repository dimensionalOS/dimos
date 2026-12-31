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

"""The sim2_ray_scene extension's build skip rule: an already-built library needs no rebuild
on every start unless global config's build_native asks for one, same as a NativeModule."""

from dimos.core.global_config import GlobalConfig
from dimos.sim2.sensors.lidar.raycasters import native


def test_cargo_build_skips_an_existing_library(tmp_path, mocker):
    target = tmp_path / "ray_scene_target"
    library = target / "release" / f"lib{native.NAME}.so"
    library.parent.mkdir(parents=True)
    library.touch()
    mocker.patch.object(native, "get_generated_data_dir", return_value=target)
    mocker.patch.object(native, "global_config", GlobalConfig(build_native=False))
    run = mocker.patch.object(native.subprocess, "run")
    embree = mocker.patch.object(native, "_embree_linux")
    assert native._cargo_build() == library
    run.assert_not_called()
    embree.assert_not_called()


def test_cargo_build_native_forces_a_rebuild(tmp_path, mocker):
    target = tmp_path / "ray_scene_target"
    library = target / "release" / f"lib{native.NAME}.so"
    library.parent.mkdir(parents=True)
    library.touch()
    mocker.patch.object(native, "get_generated_data_dir", return_value=target)
    mocker.patch.object(native, "global_config", GlobalConfig(build_native=True))
    mocker.patch.object(native, "_embree_linux", return_value=tmp_path / "embree")
    run = mocker.patch.object(native.subprocess, "run")
    assert native._cargo_build() == library
    run.assert_called_once()


def test_nix_build_skips_an_existing_library(tmp_path, mocker):
    crate = tmp_path / "crate"
    lib_dir = crate / "result-lib" / "lib"
    lib_dir.mkdir(parents=True)
    library = lib_dir / f"lib{native.NAME}.dylib"
    library.touch()
    mocker.patch.object(native, "global_config", GlobalConfig(build_native=False))
    run = mocker.patch.object(native.subprocess, "run")
    assert native.nix_build(crate, native.NAME) == library
    run.assert_not_called()


def test_nix_build_native_forces_a_rebuild(tmp_path, mocker):
    crate = tmp_path / "crate"
    lib_dir = crate / "result-lib" / "lib"
    lib_dir.mkdir(parents=True)
    library = lib_dir / f"lib{native.NAME}.dylib"
    library.touch()
    mocker.patch.object(native, "global_config", GlobalConfig(build_native=True))
    mocker.patch.object(native, "get_project_root", return_value=tmp_path)
    run = mocker.patch.object(native.subprocess, "run")
    assert native.nix_build(crate, native.NAME) == library
    run.assert_called_once()
