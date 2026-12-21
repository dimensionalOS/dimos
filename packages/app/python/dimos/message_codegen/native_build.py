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

"""Add DimOS SDK discovery to the published CDR generator toolchain."""

import json
from pathlib import Path

from dimos_cdrgen.native_build import write_cmake_toolchain as library_toolchain

import dimos
from dimos import DIMOS_PROJECT_ROOT


def write_cmake_toolchain(prefix: Path, destination: Path) -> Path:
    """Export the library toolchain and retain optional DimOS SDK discovery."""
    result = library_toolchain(prefix, destination)
    # A wheel holds the SDK inside the package. A checkout holds it at the repository root.
    installed = [Path(folder) / "_native/cpp" for folder in dimos.__path__]
    for sdk in [*installed, DIMOS_PROJECT_ROOT / "packages/dimos-core/native_cpp"]:
        if (sdk / "dimos_nativeConfig.cmake").is_file():
            with result.open("a") as output:
                output.write("list(APPEND CMAKE_PREFIX_PATH " + json.dumps(str(sdk)) + ")\n")
            break
    return result
