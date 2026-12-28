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
import importlib
import importlib.machinery
import importlib.util
from pathlib import Path
import subprocess
import sys
import threading
from types import ModuleType
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, Field, field_validator
from scipy.spatial.transform import Rotation

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.m20_sim2.sensors.ray_scene import Poses, RaySceneRaycaster
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2 as LCMPointCloud2
from dimos.msgs.raw.sensor_msgs.PointField import PointField
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.robot.assets.model import UsdModel
from dimos.sim2.geometry.poses import pose_array, poses_by_id
from dimos.sim2.sensors.lidar.config import Raycaster
from dimos.sim2.sensors.lidar.modules.lidar import LidarSweep
from dimos.utils.data import get_generated_data_dir, get_project_root

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-m20sim/crates/dimos-sim2-gpu-ray-scene"
NAME = "sim2_gpu_ray_scene"
_loading = threading.Lock()
_loaded: list[ModuleType] = []


def gpu_ray_scene_native(rebuild: bool = False) -> ModuleType:
    """The extension: an install's, else a checkout's build (cargo on Linux, where a nix glibc newer than the system's cannot load into the venv's Python; nix on macOS)."""
    with _loading:
        if not _loaded:
            _loaded.append(_installed() or _checkout_build(rebuild))
        return _loaded[0]


def _installed() -> ModuleType | None:
    try:
        return importlib.import_module(f"{__package__}.{NAME}")
    except ModuleNotFoundError:
        return None


def _checkout_build(rebuild: bool) -> ModuleType:
    library = _cargo_build(rebuild) if sys.platform == "linux" else _nix_build(rebuild)
    loader = importlib.machinery.ExtensionFileLoader(NAME, str(library))
    spec = importlib.util.spec_from_file_location(NAME, library, loader=loader)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def _nix_build(rebuild: bool) -> Path:
    out = CRATE / "result-lib"
    if rebuild or not out.exists():
        native = get_project_root() / "native" / "rust"
        build = ["nix", "build", "-L", "-f", str(native), f"{CRATE.name}.lib"]
        subprocess.run([*build, "--out-link", str(CRATE / "result")], check=True)
    return next((out / "lib").glob(f"lib{NAME}.*"))


def _cargo_build(rebuild: bool) -> Path:
    target = get_generated_data_dir("m20_sim2/gpu_ray_scene_target")
    library = target / "release" / f"lib{NAME}.so"
    if rebuild or not library.exists():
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

    def load(self, scene: UsdModel, excluded_bodies: tuple[str, ...] = ()) -> None:
        super().load(scene, excluded_bodies)
        model, ray_scene = self.geometry.model, self._scene
        shapes = np.concatenate([ray_scene._planes, ray_scene._rounded]).astype(np.int64)
        # Whether anything the rays see moves: a moving body's triangles, or a plane or rounded geom off the world body.
        self.moves = bool(len(ray_scene._bodies)) or bool(
            np.any(model.body_weldid[model.geom_bodyid[shapes]] != 0)
        )
        self._still = tuple(np.array(a, dtype=np.float64) for a in ray_scene.poses())

    def scene_poses(self, sample: WorldState) -> Poses:
        """Where ``sample`` puts what the rays see (the poses at load when nothing moves)."""
        if not self.moves:
            return self._still
        self.set_poses(sample)
        return tuple(np.array(a, dtype=np.float64) for a in self._scene.poses())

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

    def __init__(self, data: bytes, point_step: int, frame_id: str, ts: float) -> None:
        self._packed, self._point_step, self._decoded = data, point_step, False
        super().__init__(frame_id=frame_id, ts=ts)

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
        ts = self.ts or 0.0
        msg.header.stamp = Time(sec=int(ts), nsec=int((ts - int(ts)) * 1e9))
        count = len(self)
        msg.height, msg.width = (1, count) if count else (0, 0)
        msg.fields = _point_fields()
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

    def open(self, raycaster: Raycaster) -> None:
        super().open(raycaster)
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
            returns = None if response is None else _returns(response.model)
            self.gpu = raycaster.lidar(pattern.turn(), pattern.beams, returns)
            self._gpu_pattern, self._gpu_raycaster = pattern, raycaster

    def cast(self, start: int) -> tuple[PointCloud2, PointCloud2 | None] | None:
        if self.gpu is None:
            return super().cast(start)
        c = self.sensor
        duration = round(1e9 / c.scan_hz)
        steps, offsets = self._gpu_pattern.steps(start, duration)
        # The geometry held per motion interval, each interval's pose the latest at its first step.
        held = offsets // round(1e9 / c.motion_hz)
        intervals, buckets = np.unique(held, return_inverse=True)
        positions, rotations, poses = [], [], []
        for interval in intervals:
            stamp = start + int(offsets[np.argmax(held == interval)])
            state = next((s for s in reversed(self._history) if s.header.time_ns <= stamp), None)
            if state is None or stamp - state.header.time_ns > c.max_pose_gap_ns:
                self._count("gaps")
                return None
            pose = pose_array(poses_by_id(state)[c.frame_id])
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
                "seed": (int(c.seed), int(self._epoch), int(start)),
                "range_std": float(c.range_std),
                "min_range": float(c.min_range),
                "max_range": float(c.max_range),
            }
        )
        step = gpu_ray_scene_native().POINT_STEP
        return PackedPointCloud2(data, step, c.frame_id, start / 1e9), None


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
    out["incidence_deg"] = [float(x) for x in model.incidence_deg]
    out["incidence_p_return"] = [float(x) for x in model.incidence_p_return]
    return out
