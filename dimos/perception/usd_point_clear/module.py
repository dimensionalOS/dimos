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

"""Native cloud -> cloud with every point inside a USD's geometry cleared (UsdPointClear), posed by tf at the cloud's stamp."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any, Literal

from pydantic import Field, field_validator

from dimos.constants import CACHE_DIR
from dimos.core.core import rpc
from dimos.core.hardware_files import hardware_file_topics
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport_factory import make_transport
from dimos.msgs.files.FileInfo import FileInfo
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage

# Where "<namespace>/" goes in a hardware file channel; the native side fills it per namespace.
_NAMESPACE = "{namespace}"


class UsdPointClearConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/perception/usd_point_clear/rust"
    executable: str = "result/bin/usd_point_clear"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True

    # A local .usda/.usdc (what it references resolves beside it); "" fetches every HardwareModule's
    # hardware.usda at or under `namespace` over the hardware file topics instead.
    usd_path: str = ""
    # The namespace usd_path's prims sit under on tf, as a HardwareModule there names its frames.
    usd_namespace: str = ""
    # The root namespace whose HardwareModules are found from tf and fetched ("" is every one).
    namespace: str = ""
    # auto: collision prims when the USD has any, else what renders.
    geometry: Literal["auto", "collision", "render"] = "auto"
    # Meters every shape is inflated by.
    padding: float = Field(default=0.03, ge=0.0, le=10.0)
    # One point per voxel of this edge before filtering; 0 keeps every point.
    voxel_size: float = Field(default=0.0, ge=0.0, le=100.0)
    # exact: each mesh voxelized at mesh_resolution (clears at most one cell diagonal past the padding);
    # hull: its convex hull's planes, larger than a non-convex mesh and slower per point.
    mesh_mode: Literal["exact", "hull"] = "exact"
    mesh_resolution: float = Field(default=0.01, ge=0.0001, le=1.0)
    # A cloud ahead of tf waits this many sample periods of the slowest moving tf edge it needs, then is dropped.
    tf_wait_periods: float = Field(default=2.0, ge=0.0, le=1000.0)
    cache_dir: str = str(CACHE_DIR / "hardware_files")
    # Filled at start from the active transport: the hardware file channels and session.
    hardware_file_request: str = ""
    hardware_file_response: str = ""
    hardware_file_session: dict[str, Any] = Field(default_factory=dict)

    @field_validator("usd_path")
    @classmethod
    def _absolute(cls, usd_path: str) -> str:
        # The native process runs in its source directory, not the caller's.
        return str(Path(usd_path).expanduser().resolve()) if usd_path else usd_path


class UsdPointClear(NativeModule):
    """Clears the points of a cloud inside a USD's geometry (a lidar's own robot), each shape posed by tf at the cloud's stamp."""

    config: UsdPointClearConfig

    raw_cloud: In[PointCloud2]
    tf: In[TFMessage]
    tf_static: In[TFMessage]
    filtered_cloud: Out[PointCloud2]

    @rpc
    def start(self) -> None:
        # The transport is settled only now, after the blueprint built the config.
        request, response = (
            make_transport(topic, FileInfo).channel for topic in hardware_file_topics(_NAMESPACE)
        )
        self.config.hardware_file_request = request.replace(f"{_NAMESPACE}/", _NAMESPACE)
        self.config.hardware_file_response = response.replace(f"{_NAMESPACE}/", _NAMESPACE)
        self.config.hardware_file_session = self._session().to_wire()
        super().start()


if TYPE_CHECKING:
    UsdPointClear()
