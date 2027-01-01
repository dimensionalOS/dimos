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

"""Python interface to the Rust voxel ray-tracing mapper."""

from __future__ import annotations

try:
    from dimos_voxel_ray_tracing import (  # noqa: F401  (re-exported)
        SeededRegion,
        VoxelRayMapper,
    )
except ModuleNotFoundError as error:
    raise ModuleNotFoundError(
        "dimos_voxel_ray_tracing is not built, and it is not on PyPI. In a checkout run: "
        "uv run maturin develop --release --uv "
        "-m packages/dimos-mapping/crates/dimos-voxel-ray-tracing/py/Cargo.toml",
        name=error.name,
    ) from error
