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
"""A lidar twin's rays on the GPU (the sim2_gpu_ray_scene extension: wgpu ray queries, Vulkan on Linux, Metal on macOS). ``GpuRaySceneRaycaster`` is the Embree ray scene's drop-in (sim2's Raycaster protocol); a ``GpuSweepLidarModule`` with it casts each whole sweep in one GPU submission, its returns noised and its points packed as PointCloud2 data on the GPU, so the CPU only reads the poses and sends the bytes."""

from __future__ import annotations

from dataclasses import replace
from functools import partial
import importlib
import importlib.machinery
import importlib.util
import os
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
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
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
        env = {**os.environ, "CARGO_TARGET_DIR": str(target)}
        subprocess.run(build, check=True, cwd=get_project_root(), env=env)
    return library


class GpuLidarConfig(BaseModel):
    """How the GPU work is tuned."""

    # Threads a compute workgroup (a power of two; 256 fills an NVIDIA or Apple GPU's SIMD groups 8 deep).
    workgroup_size: int = Field(default=256, ge=32)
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

    def native_scene(self) -> Any:
        return partial(
            gpu_ray_scene_native().Scene,
            workgroup_size=self.config.workgroup_size,
            high_performance=self.config.high_performance,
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


# The GPU's points, as PointCloud2 fields: name, byte offset, datatype.
_FIELDS = (
    ("x", 0, PointField.FLOAT32),
    ("y", 4, PointField.FLOAT32),
    ("z", 8, PointField.FLOAT32),
    ("intensity", 12, PointField.FLOAT32),
    ("offset_time", 16, PointField.UINT32),
    ("tag", 20, PointField.UINT8),
    ("line", 21, PointField.UINT8),
)


def _point_fields() -> list[PointField]:
    fields = []
    for name, offset, datatype in _FIELDS:
        field = PointField()
        field.name, field.offset, field.datatype, field.count = name, offset, datatype, 1
        fields.append(field)
    return fields


class PackedPointCloud2(PointCloud2):
    """A PointCloud2 whose wire bytes the GPU packed: encoding sends them as they are, and its points are decoded only if something in this process reads them."""

    def __init__(self, data: bytes, point_step: int, frame_id: str, ts: float) -> None:
        self._packed, self._point_step, self._decoded = data, point_step, False
        super().__init__(frame_id=frame_id, ts=ts)

    @property  # type: ignore[override]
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
        return msg.lcm_encode()  # type: ignore[no-any-return]


class GpuSweepLidarModule(SimLidarModule):
    """sim2's lidar module, each sweep cast whole on the GPU when its raycaster is a GpuRaySceneRaycaster and its pattern and returns have a GPU form (a pattern with ``turn``, ``steps`` and ``beams``; returns with a ReturnModel ``model``, or none); otherwise sim2's sweep, ray batch by ray batch."""

    def open_sensor(self, scene: UsdModel) -> None:
        super().open_sensor(scene)
        self._gpu: Any = None
        # Duck-typed: a pattern and response the GPU sweep can take have these attributes.
        pattern: Any = self._pattern
        response: Any = self._response
        raycaster: Any = self.raycaster
        sensor = self.config.sensor
        on_gpu = (
            isinstance(raycaster, GpuRaySceneRaycaster)
            and all(hasattr(pattern, name) for name in ("turn", "steps", "beams"))
            and (response is None or hasattr(response, "model"))
            # The world-frame truth cloud is sim2's sweep's.
            and not sensor.publish_truth
        )
        if on_gpu:
            returns = None if response is None else _returns(response.model)
            self._gpu = raycaster.lidar(pattern.turn(), pattern.beams, returns)

    def measure(self, sample: WorldState) -> tuple[PointCloud2, PointCloud2 | None] | None:  # type: ignore[override]
        if getattr(self, "_gpu", None) is None:
            return super().measure(sample)
        c = replace(self.config.sensor, frame_id=self.tf_frames[self.config.sensor.frame_id])
        # The history and timing as SimLidarModule.measure keeps them.
        due = self._sampling.due(sample.header)
        if sample.header.epoch < self._epoch:
            return None
        if sample.header.epoch != self._epoch:
            self._history.clear()
            self._epoch = sample.header.epoch
        if self._history and sample.header.time_ns <= self._history[-1].header.time_ns:
            return None
        self._history.append(sample)
        cutoff = sample.header.time_ns - round(2e9 / c.scan_hz)
        while len(self._history) > 2 and self._history[1].header.time_ns < cutoff:
            self._history.popleft()
        if len(self._history) > 4096:
            raise ValueError("lidar history exceeds the bounded input budget")
        if not due:
            return None
        duration = round(1e9 / c.scan_hz)
        start = sample.header.time_ns - duration
        if start < self._history[0].header.time_ns:
            self.count("gaps")
            return None
        pattern: Any = self._pattern
        raycaster: Any = self.raycaster
        steps, offsets = pattern.steps(start, duration)
        # The geometry held per motion interval, each interval's pose the latest at its first step.
        held = offsets // round(1e9 / c.motion_hz)
        intervals, buckets = np.unique(held, return_inverse=True)
        positions, rotations, poses = [], [], []
        for interval in intervals:
            stamp = start + int(offsets[np.argmax(held == interval)])
            state = next((s for s in reversed(self._history) if s.header.time_ns <= stamp), None)
            if state is None or stamp - state.header.time_ns > c.max_pose_gap_ns:
                self.count("gaps")
                return None
            pose = pose_array(poses_by_id(state)[c.frame_id])
            positions.append(pose[:3])
            rotations.append(Rotation.from_quat(pose[3:]).as_matrix().ravel())
            poses.append(raycaster.scene_poses(state))
        data = self._gpu.sweep(
            np.ascontiguousarray(steps, dtype=np.uint64),
            np.ascontiguousarray(offsets, dtype=np.uint32),
            np.ascontiguousarray(buckets, dtype=np.uint32),
            np.array(positions, dtype=np.float64).reshape(-1, 3),
            np.array(rotations, dtype=np.float64).reshape(-1, 9),
            poses,
            (int(c.seed), int(sample.header.epoch), int(start)),
            float(c.range_std),
            float(c.min_range),
            float(c.max_range),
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
    )
    out: dict[str, Any] = {name: float(getattr(model, name)) for name in names}
    out["incidence_deg"] = [float(x) for x in model.incidence_deg]
    out["incidence_p_return"] = [float(x) for x in model.incidence_p_return]
    return out
