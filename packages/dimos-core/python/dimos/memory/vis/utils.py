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

from __future__ import annotations

# Rerun voxel render size at each replay tool's default voxel size.
DEFAULT_RENDER_VOXEL = 0.05


def default_render_voxel(voxel_size: float, default_voxel_size: float) -> float:
    """Rerun voxel render size, scaled with the configured voxel size."""
    return DEFAULT_RENDER_VOXEL * (voxel_size / default_voxel_size)
