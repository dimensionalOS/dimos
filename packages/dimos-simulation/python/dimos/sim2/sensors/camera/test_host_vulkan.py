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

"""The host's NVIDIA Vulkan driver for a nix-built binary, found from this host's real linker cache and libraries."""

import json
from pathlib import Path
import sys

import pytest

from dimos.sim2.sensors.camera import host_vulkan


def manifest(directory: Path, name: str, library: str) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / name
    path.write_text(json.dumps({"ICD": {"library_path": library}}))
    return path


def test_the_first_manifest_naming_the_library_is_found(tmp_path):
    first, second = tmp_path / "etc", tmp_path / "usr"
    (first).mkdir()
    (first / "broken.json").write_text("{")
    manifest(first, "intel.json", "libvulkan_intel.so")
    wanted = manifest(second, "nvidia.json", "/usr/lib/libGLX_nvidia.so.0")
    manifest(second, "nvidia_later.json", "libGLX_nvidia.so.0")
    assert host_vulkan._manifest_for((first, second), "libGLX_nvidia") == wanted
    assert host_vulkan._manifest_for((first,), "libGLX_nvidia") is None


@pytest.mark.skipif(sys.platform != "linux", reason="ldconfig and ldd are Linux's")
def test_a_driver_s_libraries_and_their_own_dependencies_are_linked_into_one_directory(
    tmp_path, monkeypatch
):
    host = host_vulkan._host_libraries()
    # Any real library stands in for the driver: what it links, but the C runtime, comes along.
    driver = next(path for name, path in sorted(host.items()) if name.startswith("libz.so"))
    icd = manifest(tmp_path / "icd", "driver.json", str(driver))
    files = host_vulkan._driver_files(host, icd)
    assert driver in files
    assert not any(host_vulkan._RUNTIME.match(path.name) for path in files)
    monkeypatch.setattr(host_vulkan, "CACHE_DIR", tmp_path / "cache")
    linked = host_vulkan._link_dir(files)
    assert sorted(path.name for path in linked.iterdir()) == sorted(path.name for path in files)
    assert (linked / driver.name).resolve() == driver.resolve()
    # The same set is the same directory, made once.
    assert host_vulkan._link_dir(files) == linked


def test_a_driver_named_by_no_library_on_the_host_brings_nothing(tmp_path):
    icd = manifest(tmp_path, "driver.json", "libGLX_nvidia.so.0")
    assert host_vulkan._driver_files({}, icd) == []


def test_the_environment_points_the_binary_at_this_host_s_driver_if_it_has_one():
    env = host_vulkan.host_vulkan_env()
    if not env:
        # A Mac, NixOS, or a host without NVIDIA's Vulkan driver (a hosted CI runner).
        return
    assert Path(env["VK_ICD_FILENAMES"]).is_file()
    linked = Path(env["LD_LIBRARY_PATH"].split(":")[0])
    assert (linked / "libvulkan.so.1").exists()
