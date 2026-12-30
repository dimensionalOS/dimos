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
"""A lidar twin's rays on the GPU (the sim2_gpu_ray_scene extension: wgpu ray queries, Vulkan on Linux, Metal on macOS). ``GpuRaySceneRaycaster`` is the Embree ray scene's drop-in (sim2's Raycaster protocol); a ``GpuLidarSweep`` on it casts each whole sweep in one GPU submission, its returns noised and its points packed as PointCloud2 data on the GPU, so the CPU only reads the poses and sends the bytes."""

from __future__ import annotations

from functools import partial
from pathlib import Path
import subprocess
import threading
from types import ModuleType
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, Field, field_validator
from scipy.spatial.transform import Rotation

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2 as LCMPointCloud2
from dimos.msgs.raw.sensor_msgs.PointField import PointField
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2.sensors.lidar.body_poses import pose_array, poses_by_id
from dimos.sim2.sensors.lidar.config import Raycaster
from dimos.sim2.sensors.lidar.raycasters.native import load_extension, nix_build
from dimos.sim2.sensors.lidar.raycasters.ray_scene import Poses, RaySceneRaycaster
from dimos.sim2.sensors.lidar.sweep import LidarSweep
from dimos.types.timestamped import split_timestamp
from dimos.utils.data import get_generated_data_dir, get_project_root

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-simulation/crates/dimos-sim2-gpu-ray-scene"
NAME = "sim2_gpu_ray_scene"
_loading = threading.Lock()
_loaded: list[ModuleType] = []


def gpu_ray_scene_native() -> ModuleType:
    """The GPU ray scene extension, as a checkout builds it."""
    with _loading:
        if not _loaded:
            _loaded.append(load_extension(NAME, lambda: nix_build(CRATE, NAME), _cargo_build))
        return _loaded[0]


def _cargo_build() -> Path:
    target = get_generated_data_dir("sim2/gpu_ray_scene_target")
    library = target / "release" / f"lib{NAME}.so"
    build = ["cargo", "build", "--release", "-p", CRATE.name, "--features", "python"]
    subprocess.run([*build, "--target-dir", str(target)], check=True, cwd=get_project_root())
    return library


class GpuLidarConfig(BaseModel):
    """How the GPU work is tuned."""

    # Threads a compute workgroup (a power of two; 256 fills an NVIDIA or Apple GPU's SIMD groups 8 deep); the GPU's subgroup and workgroup limits bound it when a scene opens.
    workgroup_size: int = Field(default=256, gt=0)
    # The discrete GPU over the integrated one, where a machine has both.
    high_performance: bool = True

    @field_validator("workgroup_size")
    @classmethod
    def _power_of_two(cls, value: int) -> int:
        if value & (value - 1):
            raise ValueError("the workgroup size must be a power of two")
        return value


class GpuRaySceneRaycaster(RaySceneRaycaster):
    """RaySceneRaycaster with the scene's triangles in GPU acceleration structures instead of Embree's: the same rays, hits and normals."""

    def __init__(self, config: GpuLidarConfig | None = None) -> None:
        self.config = config or GpuLidarConfig()
        super().__init__(
            partial(
                gpu_ray_scene_native().Scene,
                workgroup_size=self.config.workgroup_size,
                high_performance=self.config.high_performance,
            )
        )

    def scene_poses(self, sample: WorldState) -> Poses:
        """Where ``sample`` puts what the rays see (the poses at load when nothing moves), refusing a sample of another scene as set_poses does."""
        if sample.incremental or sample.model_revision != self._revision:
            raise ValueError("body pose sample does not match the resolved scene")
        if self._scene.moves:
            self.set_poses(sample)
        return self._scene.poses

    def lidar(self, turn: NDArray[np.float64], beams: int, returns: dict[str, Any] | None) -> Any:
        """A lidar on the GPU scene: a whole turn of its sensor-frame directions (step-major) and its return model."""
        return self._scene.native.lidar(
            np.ascontiguousarray(turn, dtype=np.float64), beams, returns
        )


def _point_fields() -> list[PointField]:
    """The GPU's points as PointCloud2 fields, as the extension lays them out."""
    fields = []
    for name, offset, datatype in gpu_ray_scene_native().POINT_FIELDS:
        field = PointField()
        field.name, field.offset, field.count = name, offset, 1
        field.datatype = getattr(PointField, datatype)
        fields.append(field)
    return fields


class PackedPointCloud2(PointCloud2):
    """A PointCloud2 whose wire bytes the GPU packed: encoding sends them as they are, and its points are decoded only if something in this process reads them."""

    def __init__(
        self,
        data: bytes,
        point_step: int,
        frame_id: str,
        ts: float,
        fields: list[PointField] | None = None,
    ) -> None:
        self._packed, self._point_step, self._decoded = data, point_step, False
        # The points' fields: the extension's layout, or the sender's for a received cloud (which needs no extension).
        self._fields = _point_fields() if fields is None else fields
        super().__init__(frame_id=frame_id, ts=ts)

    @classmethod
    def lcm_decode(cls, data: bytes) -> PackedPointCloud2:
        """A sent packed cloud as it was, its points still decoded only if read (CBOR transports decode by the sent class)."""
        msg = LCMPointCloud2.lcm_decode(data)
        stamp = msg.header.stamp
        cloud = cls(
            bytes(msg.data),
            msg.point_step,
            msg.header.frame_id,
            stamp.sec + stamp.nsec / 1e9,
            list(msg.fields),
        )
        cloud.seq = msg.header.seq
        return cloud

    def __getstate__(self) -> dict[str, object]:
        # Packed bytes remain authoritative. Never pickle a decoded Open3D cache.
        keys = ("_packed", "_point_step", "_fields", "frame_id", "ts", "seq")
        return {key: self.__dict__[key] for key in keys}

    def __setstate__(self, state: dict[str, object]) -> None:
        self.__dict__.update(state)
        self._decoded = False
        self._pcd_legacy_cache = None

    @property
    def _pcd_tensor(self) -> Any:
        if not self.__dict__.get("_decoded", True):
            self._decoded = True
            self.__dict__["_tensor"] = PointCloud2.lcm_decode(self.lcm_encode())._pcd_tensor
        return self.__dict__["_tensor"]

    @_pcd_tensor.setter
    def _pcd_tensor(self, value: Any) -> None:
        self.__dict__["_tensor"] = value

    def __len__(self) -> int:
        return len(self._packed) // self._point_step

    def lcm_encode(self, frame_id: str | None = None) -> bytes:
        msg = LCMPointCloud2()
        msg.header = Header()
        msg.header.seq = self.seq
        msg.header.frame_id = frame_id or self.frame_id
        seconds, nanos = split_timestamp(self.ts or 0.0)
        msg.header.stamp = Time(sec=seconds, nsec=nanos)
        count = len(self)
        msg.height, msg.width = (1, count) if count else (0, 0)
        msg.fields = self._fields
        msg.fields_length = len(msg.fields)
        msg.point_step = self._point_step
        msg.row_step = self._point_step * count
        msg.data_length = len(self._packed)
        msg.data = self._packed
        msg.is_dense, msg.is_bigendian = True, False
        encoded: bytes = msg.lcm_encode()
        return encoded


class GpuLidarSweep(LidarSweep):
    """sim2's lidar sweep, cast whole on the GPU when its raycaster is a GpuRaySceneRaycaster and its pattern and returns have a GPU form (a pattern with ``turn``, ``steps`` and ``beams``; returns with a ReturnModel ``model``, or none); otherwise sim2's sweep, ray batch by ray batch. Lidars on one GPU scene each hold their own turn of directions on it."""

    def open(self, raycaster: Raycaster, step_ns: int) -> None:
        super().open(raycaster, step_ns)
        self.gpu: Any = None
        # Duck-typed: the GPU form is checked for below.
        pattern: Any = self._pattern
        response: Any = self._response
        if (
            isinstance(raycaster, GpuRaySceneRaycaster)
            and all(hasattr(pattern, name) for name in ("turn", "steps", "beams"))
            and (response is None or hasattr(response, "model"))
            # The world-frame truth cloud is sim2's sweep's.
            and not self.sensor.publish_truth
        ):
            raycaster.check_excluded(self.sensor.frame_id)
            returns = None if response is None else _returns(response.model)
            self.gpu = raycaster.lidar(pattern.turn(), pattern.beams, returns)
            self._gpu_pattern, self._gpu_raycaster = pattern, raycaster

    def close(self) -> None:
        # The native lidar owns a reference to the GPU scene.
        self.gpu = None
        super().close()

    def cast(self, start: int) -> tuple[PointCloud2, PointCloud2 | None] | None:
        if self.gpu is None:
            return super().cast(start)
        sensor = self.sensor
        duration = round(1e9 / sensor.scan_hz)
        steps, offsets = self._gpu_pattern.steps(start, duration)
        if not offsets.size:
            return None
        # Native points carry uint32 offsets: a longer sweep keeps int64 offsets on the per-bucket path.
        if offsets.min() < 0 or offsets.max() > np.iinfo(np.uint32).max:
            return super().cast(start)
        # A long scan can fit the timestamp field but exceed a single dispatch.
        if steps.size * self._gpu_pattern.beams > self.gpu.max_sweep_rays:
            return super().cast(start)
        # The geometry held per motion interval, each interval's pose the latest at its first step.
        held = offsets // round(1e9 / sensor.motion_hz)
        intervals, buckets = np.unique(held, return_inverse=True)
        positions, rotations, poses = [], [], []
        for interval in intervals:
            stamp = start + int(offsets[np.argmax(held == interval)])
            entry = next((entry for entry in reversed(self._history) if entry[0] <= stamp), None)
            if entry is None or stamp - entry[0] > sensor.max_pose_gap_ns:
                self._count("gaps")
                return None
            state = entry[1]
            pose = pose_array(poses_by_id(state)[sensor.frame_id])
            positions.append(pose[:3])
            rotations.append(Rotation.from_quat(pose[3:]).as_matrix().ravel())
            poses.append(self._gpu_raycaster.scene_poses(state))
        data = self.gpu.sweep(
            {
                "steps": np.ascontiguousarray(steps, dtype=np.uint64),
                "offsets_ns": np.ascontiguousarray(offsets, dtype=np.uint32),
                "buckets": np.ascontiguousarray(buckets, dtype=np.uint32),
                "sensor_pos": np.array(positions, dtype=np.float64),
                "sensor_mat": np.array(rotations, dtype=np.float64),
                "poses": poses,
                # The renderer takes three seed words; the middle one held the run count, which no longer varies.
                "seed": (int(sensor.seed), 0, int(start)),
                "range_std": float(sensor.range_std),
                "min_range": float(sensor.min_range),
                "max_range": float(sensor.max_range),
            }
        )
        native = gpu_ray_scene_native()
        step = native.POINT_STEP
        # The returns' times map through the CPU path's acquisition stamps; the other packed fields stay as packed.
        field = next(offset for name, offset, _ in native.POINT_FIELDS if name == "offset_time")
        layout = np.dtype(
            {"names": ["time"], "formats": ["<u4"], "offsets": [field], "itemsize": step}
        )
        times = np.frombuffer(data, dtype=layout)["time"]
        timing = self.timing(start, times.astype(np.int64))
        if timing is None:
            return None
        timestamp, mapped = timing
        if not np.array_equal(times, mapped):
            buffer = bytearray(data)
            np.frombuffer(buffer, dtype=layout)["time"] = mapped
            data = bytes(buffer)
        return PackedPointCloud2(data, step, sensor.frame_id, timestamp), None


def _returns(model: Any) -> dict[str, Any]:
    """A ReturnModel's fields, as the GPU lidar takes them."""
    names = (
        "blind_range",
        "max_range",
        "noise_floor_m",
        "noise_per_m",
        "incidence_exponent",
        "min_cos_incidence",
    )
    out: dict[str, Any] = {name: float(getattr(model, name)) for name in names}
    # The GPU keeps returns out to the detection range of the surfaces' (default) reflectivity, as the CPU's returns do.
    out["max_range"] = float(model.detection_range(model.default_reflectivity))
    out["incidence_deg"] = [float(angle) for angle in model.incidence_deg]
    out["incidence_p_return"] = [float(chance) for chance in model.incidence_p_return]
    return out
