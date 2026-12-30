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

import copy
from dataclasses import dataclass, replace
from functools import partial
import math
import pickle

import numpy as np
import pytest

from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2 as LCMPointCloud2
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.mid360 import Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderModule
from dimos.sim2.sensors.lidar.raycasters import lidar_render, native
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarSweep,
    GpuRaySceneRaycaster,
    PackedPointCloud2,
    _returns,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster
from dimos.sim2.state import entity_id, timestamp
from dimos.simulation.sensors.airy import pattern as airy

LIDAR_FRAME = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"


def test_auto_falls_back_only_when_native_backends_are_unavailable(mocker):
    config = lidar_render.RaycastConfig(lidar_backend="auto")
    mocker.patch.object(
        lidar_render, "gpu_ray_scene_native", side_effect=RuntimeError("no adapter")
    )
    embree = mocker.patch.object(lidar_render, "ray_scene_native")
    assert isinstance(config.make_raycaster(), RaySceneRaycaster)
    embree.side_effect = ImportError("no extension")
    assert isinstance(config.make_raycaster(), MujocoRaycaster)


def test_packed_cloud_encodes_its_bytes_and_decodes_its_points(mocker):
    points = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.float32)
    offsets = np.array([0, 1000], dtype=np.uint32)
    lines = np.array([3, 5], dtype=np.uint8)
    reference = PointCloud2.from_numpy(
        points, frame_id="lidar_link", timestamp=12.5, offset_times=offsets, lines=lines
    )
    reference.seq = 7
    packed = LCMPointCloud2.lcm_decode(reference.lcm_encode())
    # Supply the layout alongside the bytes without building the GPU extension.
    mocker.patch(
        "dimos.sim2.sensors.lidar.raycasters.gpu_lidar._point_fields", return_value=packed.fields
    )
    cloud = PackedPointCloud2(packed.data, packed.point_step, "lidar_link", 12.5)
    cloud.seq = 7
    copied = copy.deepcopy(cloud)
    assert not copied._decoded and not cloud._decoded
    assert copied.lcm_encode() == cloud.lcm_encode() == reference.lcm_encode()
    decoded = PointCloud2.lcm_decode(cloud.lcm_encode())
    assert decoded.frame_id == "lidar_link" and decoded.ts == pytest.approx(12.5)
    np.testing.assert_array_equal(decoded.points_f32().reshape(-1, 3), points)
    np.testing.assert_array_equal(decoded.offset_times_u32(), offsets)
    np.testing.assert_array_equal(decoded.lines_u8(), lines)
    # Read in this process, its points decode from its own bytes.
    np.testing.assert_array_equal(cloud.points_f32().reshape(-1, 3), points)
    restored = pickle.loads(pickle.dumps(cloud))
    assert restored.seq == 7
    np.testing.assert_array_equal(restored.points_f32().reshape(-1, 3), points)
    assert restored.lcm_encode() == cloud.lcm_encode()


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_gpu_rays_hit_what_embree_rays_hit(world, poses):
    sample = poses()
    rng = np.random.default_rng(0)
    directions = rng.normal(size=(5000, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    origins = np.broadcast_to([0.0, 0.0, 0.5], directions.shape).copy()
    casts = []
    for caster in (GpuRaySceneRaycaster(), RaySceneRaycaster()):
        caster.load(world)
        caster.set_poses(sample)
        casts.append(caster.cast(origins, directions))
    (gpu, gpu_normals), (embree, embree_normals) = casts
    assert (embree >= 0).sum() > 1000
    assert ((gpu >= 0) == (embree >= 0)).mean() > 0.999
    both = (gpu >= 0) & (embree >= 0)
    # Both take the triangles as float32; the GPU tests the analytic geoms in float32 too.
    assert np.abs(gpu[both] - embree[both]).max() < 1e-3
    assert np.abs(gpu_normals[both] - embree_normals[both]).max() < 1e-3


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_a_gpu_sweep_is_the_airys_rays_cast_from_each_pose(world, poses):
    sample = poses()
    gpu, embree = GpuRaySceneRaycaster(), RaySceneRaycaster()
    for caster in (gpu, embree):
        caster.load(world)
        caster.set_poses(sample)
    scan = AiryScan(3)
    lidar = gpu.lidar(scan.turn(), scan.beams, None)
    steps, offsets = scan.steps(0, 100_000_000)
    # Two pose buckets, the Airy's dome facing down (it looks up and out): the second 0.2 m higher and turned about z.
    buckets = (offsets >= 50_000_000).astype(np.uint32)
    positions = np.array([[0.0, 0.0, 0.5], [0.0, 0.0, 0.7]])
    down = np.diag([1.0, -1.0, -1.0])
    turned = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    rotations = np.stack([down, turned @ down])
    scene_poses = gpu.scene_poses(sample)
    data = lidar.sweep(
        {
            "steps": steps.astype(np.uint64),
            "offsets_ns": offsets.astype(np.uint32),
            "buckets": buckets,
            "sensor_pos": positions,
            "sensor_mat": rotations.reshape(2, 9),
            "poses": [scene_poses, scene_poses],
            "seed": (0, 0, 0),
            "range_std": 0.0,
            "min_range": 0.0,
            "max_range": math.inf,
        }
    )
    step = gpu_ray_scene_native().POINT_STEP
    cloud = PointCloud2.lcm_decode(PackedPointCloud2(data, step, "lidar_link", 0.0).lcm_encode())
    directions, ray_offsets, lines = scan.rays(0, 100_000_000)
    ray_buckets = np.repeat(buckets, airy.BEAMS)
    expected = []
    for bucket in (0, 1):
        rays = ray_buckets == bucket
        world_rays = directions[rays] @ rotations[bucket].T
        origins = np.broadcast_to(positions[bucket], world_rays.shape).copy()
        distance, _ = embree.cast(origins, world_rays)
        hit = distance >= 0
        expected.append(
            (directions[rays][hit] * distance[hit, None], ray_offsets[rays][hit], lines[rays][hit])
        )
    points = np.concatenate([entry[0] for entry in expected])
    assert len(points) > 5000
    keys = np.concatenate([entry[1] for entry in expected]) * 256 + np.concatenate(
        [entry[2] for entry in expected]
    )
    got_keys = cloud.offset_times_u32().astype(np.int64) * 256 + cloud.lines_u8()
    # In ray order, as the sweep fires them.
    assert np.all(np.diff(got_keys) > 0)
    # Rays grazing an edge may hit on one and miss on the other.
    common, mine, theirs = np.intersect1d(got_keys, keys, return_indices=True)
    assert len(common) >= 0.999 * max(len(keys), len(got_keys))
    np.testing.assert_allclose(cloud.points_f32().reshape(-1, 3)[mine], points[theirs], atol=1e-3)


@dataclass(frozen=True)
class _DownwardAiry(AiryScan):
    """The Airy's pattern turned to look down, so the pushers' ground and boxes are in view."""

    def turn(self) -> np.ndarray:
        return super().turn() * [1.0, 1.0, -1.0]

    def rays(self, start_ns: int, duration_ns: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        directions, offsets, lines = super().rays(start_ns, duration_ns)
        return directions * [1.0, 1.0, -1.0], offsets, lines


class _Recorder:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, message: PointCloud2) -> None:
        self.messages.append(message)


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_the_gpu_renderer_sweeps_what_sim2s_module_sweeps_while_the_sensor_moves(world, poses):
    sensor = LidarConfig(
        LIDAR_FRAME,
        pattern=partial(_DownwardAiry, 3),
        motion_hz=50,
        min_range=0.0,
        max_range=100.0,
        publish_truth=False,
    )
    gpu = LidarRenderModule(lidars=("lidar",), lidar_backend="gpu")
    sent = _Recorder()
    gpu.add_lidar(sensor, sent, _Recorder(), "lidar")
    cpu = SimLidarModule(scene=world, usd=world, sensor=sensor, raycaster=RaySceneRaycaster)
    modules = (gpu, cpu)
    for module in modules:
        module.open_sensor(world)
    assert gpu._sweeps[LIDAR_FRAME].gpu is not None
    try:
        # The sensor slides along x through the sweep, 2 ms a sample, as sim2's motion test moves it.
        cpu_scan = None
        for tick in range(51):
            sample = poses(tick * 2_000_000)
            sample.timestamp = timestamp(4_000_000_000 + tick * 5_000_000)
            body = next(b for b in sample.bodies if b.entity_id == entity_id(LIDAR_FRAME))
            body.pose.position.x += tick * 0.002
            gpu.acquire(sample, latest=True)
            scan = cpu.measure(sample)
            if scan is not None:
                cpu_scan = scan[0]
    finally:
        for module in modules:
            module.close_sensor()
            module.dispose()
    assert gpu._sweeps[LIDAR_FRAME].gpu is None
    assert not gpu._raycasters
    assert not hasattr(cpu.raycaster, "_scene")
    (gpu_scan,) = sent.messages
    assert cpu_scan is not None
    assert isinstance(gpu_scan, PackedPointCloud2)
    assert gpu_scan.frame_id == cpu_scan.frame_id and gpu_scan.ts == cpu_scan.ts
    assert len(cpu_scan.points_f32()) // 3 > 1000
    keys = [
        c.offset_times_u32().astype(np.int64) * 256 + c.lines_u8() for c in (gpu_scan, cpu_scan)
    ]
    common, mine, theirs = np.intersect1d(*keys, return_indices=True)
    assert len(common) >= 0.999 * max(map(len, keys))
    np.testing.assert_allclose(
        gpu_scan.points_f32().reshape(-1, 3)[mine],
        cpu_scan.points_f32().reshape(-1, 3)[theirs],
        atol=1e-3,
    )


def test_the_gpu_returns_reach_as_far_as_the_cpu_returns_do():
    for reflectivity in (0.1, 0.2, 0.9):
        model = replace(AiryReturns().model, default_reflectivity=reflectivity)
        assert _returns(model)["max_range"] == pytest.approx(model.detection_range(reflectivity))


def test_airy_keeps_every_firing_at_fractional_boundaries():
    scan = AiryScan(1)
    duration = round(1e9 / 30)
    for start in (0, 10_000_000_000_000_000):
        batches = [scan.steps(start + tick * duration, duration) for tick in range(3)]
        steps = np.concatenate([batch[0] for batch in batches])
        assert len(steps) == 900
        np.testing.assert_array_equal(np.diff(steps), 1)
        for _, offsets in batches:
            assert offsets.min() >= 0 and offsets.max() < duration


def test_no_firings_skip_both_sweep_paths(mocker):
    sensor = LidarConfig("mount", pattern=partial(AiryScan, 100), scan_hz=100, publish_truth=False)
    sweep = GpuLidarSweep(sensor, lambda _: None)
    sweep.open(mocker.Mock())
    assert sweep.cast(900_000_000) is None
    sweep.open(mocker.Mock(spec=GpuRaySceneRaycaster))
    assert sweep.cast(900_000_000) is None
    sweep.gpu.sweep.assert_not_called()


def test_slow_scan_keeps_int64_until_acquisition_mapping(mocker):
    sensor = LidarConfig("mount", pattern=partial(AiryScan, 5), scan_hz=0.2, publish_truth=False)
    sweep = GpuLidarSweep(sensor, lambda _: None)
    sweep.open(mocker.Mock(spec=GpuRaySceneRaycaster))
    general = mocker.patch("dimos.sim2.sensors.lidar.sweep.LidarSweep.cast", return_value=None)
    assert sweep.cast(0) is None
    general.assert_called_once_with(0)
    sweep.gpu.sweep.assert_not_called()


def test_large_sweep_uses_motion_batches_when_it_exceeds_the_adapter_limit(mocker):
    sensor = LidarConfig("mount", pattern=partial(AiryScan, 1), scan_hz=1 / 3, publish_truth=False)
    sweep = GpuLidarSweep(sensor, lambda _: None)
    sweep.open(mocker.Mock(spec=GpuRaySceneRaycaster))
    sweep.gpu.max_sweep_rays = 65535 * 32
    general = mocker.patch("dimos.sim2.sensors.lidar.sweep.LidarSweep.cast", return_value=None)
    assert sweep.cast(0) is None
    general.assert_called_once_with(0)
    sweep.gpu.sweep.assert_not_called()


def test_packed_sweep_rejects_a_visible_mount(mocker):
    mocker.patch("dimos.sim2.sensors.lidar.raycasters.gpu_lidar.gpu_ray_scene_native")
    raycaster = GpuRaySceneRaycaster()
    sees = mocker.patch.object(raycaster, "sees", return_value=True)
    sensor = LidarConfig("mount", pattern=partial(AiryScan, 1), publish_truth=False)
    with pytest.raises(ValueError, match="leave it out"):
        GpuLidarSweep(sensor, lambda _: None).open(raycaster)
    sees.assert_called_once_with("mount")


def test_first_embree_download_has_a_writable_parent(tmp_path, mocker):
    mocker.patch.object(native, "get_generated_data_dir", side_effect=lambda path: tmp_path / path)

    def download(url, archive):
        archive.write_bytes(b"invalid")

    mocker.patch.object(native.urllib.request, "urlretrieve", side_effect=download)
    with pytest.raises(RuntimeError, match="sha256"):
        native._embree_linux()


def test_auto_probes_once_in_module_build(mocker, request, tmp_path):
    renderer = LidarRenderModule(lidars=("lidar",), lidar_backend="auto")
    request.addfinalizer(renderer.dispose)
    probe = mocker.patch.object(lidar_render, "gpu_ray_scene_native")
    load = mocker.patch.object(lidar_render, "ray_scene_native")
    gpu = mocker.patch.object(lidar_render, "GpuRaySceneRaycaster")
    renderer.build()
    mid360 = LidarConfig("mount", pattern=partial(Mid360Scan, tmp_path / "fourier.npz"))
    airy = LidarConfig("mount", pattern=partial(AiryScan, 3))
    mid360_sweep = GpuLidarSweep(mid360, renderer.count)
    airy_sweep = GpuLidarSweep(airy, renderer.count)
    assert type(renderer._factory(mid360_sweep.auto_backend)) is RaySceneRaycaster
    assert renderer._factory(airy_sweep.auto_backend) is gpu.return_value
    probe.return_value.adapter.assert_called_once()
    load.assert_called_once()


def test_auto_uses_available_gpu_when_embree_is_missing(mocker):
    mocker.patch.object(lidar_render, "gpu_ray_scene_native")
    mocker.patch.object(lidar_render, "ray_scene_native", side_effect=ImportError("no Embree"))
    gpu = mocker.patch.object(lidar_render, "GpuRaySceneRaycaster")
    config = lidar_render.RaycastConfig(lidar_backend="auto")
    assert config.make_raycaster("embree") is gpu.return_value
