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
import shutil
import sys

import numpy as np
import pytest

from dimos.core.global_config import GlobalConfig
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.protocol.encode import cbor
from dimos.sim2.conftest import STEP_NS
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.mid360 import Mid360Scan
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.sensors.lidar.modules.render_module import LidarRenderModule
from dimos.sim2.sensors.lidar.raycasters import gpu_lidar, lidar_render, native
from dimos.sim2.sensors.lidar.raycasters.gpu_lidar import (
    GpuLidarConfig,
    GpuLidarSweep,
    GpuRaySceneRaycaster,
    PackedPointCloud2,
    _returns,
    gpu_ray_scene_native,
)
from dimos.sim2.sensors.lidar.raycasters.mujoco import MujocoRaycaster
from dimos.sim2.sensors.lidar.raycasters.ray_scene import RaySceneRaycaster, UncastableSceneError
from dimos.sim2.sensors.lidar.raycasters.test_ray_scene import pushers  # noqa: F401
from dimos.sim2.sensors.lidar.test_mid360 import calibration  # noqa: F401
from dimos.sim2.state import (
    body_ids,
    body_names,
    body_rows,
    joint_ids,
    joint_rows,
    unix_time,
    world_state,
)
from dimos.simulation.sensors.airy import pattern as airy
from dimos.simulation.sim_world.body import SCENE_VISUAL_GROUP

LIDAR_FRAME = "world/world/left_mount/cartesian_pusher/base_link/carriage/tool/lidar"


@pytest.fixture
def gpu_extension():
    """The GPU extension, built in a checkout by cargo on Linux and by nix elsewhere; a runner without that tool skips."""
    tool = "cargo" if sys.platform == "linux" else "nix"
    if shutil.which(tool) is None:
        pytest.skip(f"building the GPU extension needs {tool}")
    return gpu_ray_scene_native()


def test_auto_falls_back_only_when_native_backends_are_unavailable(mocker):
    config = lidar_render.RaycastConfig(lidar_backend="auto")
    mocker.patch.object(
        lidar_render, "gpu_ray_scene_native", side_effect=RuntimeError("no adapter")
    )
    embree = mocker.patch.object(lidar_render, "ray_scene_native")
    assert config.prepare_raycaster() == {"embree": RaySceneRaycaster}
    embree.side_effect = ImportError("no extension")
    assert config.prepare_raycaster() == {"mujoco": MujocoRaycaster}


@pytest.mark.parametrize(("backend", "falls_back"), [("auto", True), ("embree", False)])
def test_only_auto_falls_back_to_mujoco_for_a_scene_a_ray_scene_cannot_cast(
    mocker, backend, falls_back
):
    config = lidar_render.RaycastConfig(lidar_backend=backend)
    native_caster = mocker.Mock(spec=RaySceneRaycaster)
    native_caster.load.side_effect = UncastableSceneError("a ray scene cannot cast against hfield")
    mujoco_load = mocker.patch.object(MujocoRaycaster, "load")
    scene = mocker.Mock()
    if not falls_back:
        with pytest.raises(UncastableSceneError):
            config.load_raycaster({"embree": lambda: native_caster}, scene, ("mount",), "embree")
        mujoco_load.assert_not_called()
        return
    caster = config.load_raycaster({"embree": lambda: native_caster}, scene, ("mount",), "embree")
    assert isinstance(caster, MujocoRaycaster)
    mujoco_load.assert_called_once_with(scene, ("mount",), cast_group=SCENE_VISUAL_GROUP)
    native_caster.close.assert_called_once()


@pytest.mark.self_hosted  # MuJoCo's native USD importer, Embree and a GPU with ray queries.
@pytest.mark.parametrize(
    ("pattern", "caster"),
    [("mid360", RaySceneRaycaster), ("airy", GpuRaySceneRaycaster)],
)
def test_auto_casts_a_mid360_on_embree_and_an_airy_on_the_gpu(
    world, mujoco_usd, calibration, pattern, caster
):
    patterns = {"mid360": partial(Mid360Scan, calibration), "airy": partial(AiryScan, 3)}
    lidar = SimLidarModule(
        scene=world,
        usd=world,
        sensor=LidarConfig(LIDAR_FRAME, pattern=patterns[pattern], publish_truth=False),
        lidar_backend="auto",
        sim_step_ns=STEP_NS,
    )
    try:
        lidar.build()
        lidar.open_sensor(world)
        assert type(lidar.raycaster) is caster
    finally:
        lidar.close_sensor()
        lidar.dispose()


@pytest.mark.self_hosted
def test_packed_cloud_encodes_its_bytes_and_decodes_its_points(gpu_extension):
    rng = np.random.default_rng(0)
    points = rng.normal(size=(100, 3)).astype(np.float32)
    packed = np.zeros(
        100,
        dtype=[
            ("xyz", "<f4", 3),
            ("i", "<f4"),
            ("t", "<u4"),
            ("tag", "u1"),
            ("line", "u1"),
            ("_", "V2"),
        ],
    )
    packed["xyz"], packed["t"], packed["line"] = points, np.arange(100) * 1000, np.arange(100) % 96
    cloud = PackedPointCloud2(packed.tobytes(), 24, "lidar_link", 12.5)
    cloud.seq = 7
    copied = copy.deepcopy(cloud)
    assert copied.lcm_encode() == cloud.lcm_encode()
    decoded = PointCloud2.lcm_decode(cloud.lcm_encode())
    assert decoded.frame_id == "lidar_link" and decoded.ts == pytest.approx(12.5)
    np.testing.assert_array_equal(decoded.points_f32().reshape(-1, 3), points)
    np.testing.assert_array_equal(decoded.offset_times_u32(), packed["t"])
    np.testing.assert_array_equal(decoded.lines_u8(), packed["line"])
    # Read in this process, its points decode from its own bytes.
    np.testing.assert_array_equal(cloud.points_f32().reshape(-1, 3), points)
    restored = pickle.loads(pickle.dumps(cloud))
    assert restored.seq == 7
    np.testing.assert_array_equal(restored.points_f32().reshape(-1, 3), points)
    assert restored.lcm_encode() == cloud.lcm_encode()
    # CBOR transports decode by the sent class: it comes back packed, as sent.
    received = cbor.decode(cbor.encode(cloud))
    assert isinstance(received, PackedPointCloud2)
    assert (received.frame_id, received.seq) == ("lidar_link", 7)
    assert received.ts == pytest.approx(12.5)
    assert received.lcm_encode() == cloud.lcm_encode()
    np.testing.assert_array_equal(received.points_f32().reshape(-1, 3), points)


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_gpu_rays_hit_what_embree_rays_hit(pushers):
    world, sample = pushers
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
def test_a_gpu_sweep_is_the_airys_rays_cast_from_each_pose(pushers):
    world, sample = pushers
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
    poses = gpu.scene_poses(sample)
    data = lidar.sweep(
        {
            "steps": steps.astype(np.uint64),
            "offsets_ns": offsets.astype(np.uint32),
            "buckets": buckets,
            "sensor_pos": positions,
            "sensor_mat": rotations.reshape(2, 9),
            "poses": [poses, poses],
            "seed": (0, 0),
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
    gpu = LidarRenderModule(lidars=("lidar",), lidar_backend="gpu", sim_step_ns=STEP_NS)
    sent = _Recorder()
    gpu.add_lidar(sensor, sent, _Recorder(), "lidar")
    cpu = SimLidarModule(
        scene=world, usd=world, sensor=sensor, raycaster=RaySceneRaycaster, sim_step_ns=STEP_NS
    )
    modules = (gpu, cpu)
    for module in modules:
        module.build()
        module.open_sensor(world)
    assert gpu.statistics()["gpu_lidars"] == 1
    try:
        # The sensor slides along x through the sweep, 2 ms a sample, as sim2's motion test moves it.
        cpu_scan = None
        for tick in range(51):
            sample = poses(tick * 2_000_000)
            sample.timestamp = unix_time(4_000_000_000 + tick * 5_000_000)
            rows = body_rows(sample)
            rows[body_names(sample).index(LIDAR_FRAME), 0] += tick * 0.002
            joints, properties = joint_rows(sample), sample.cbor_observations
            sample = world_state(
                sample, body_ids(sample), rows, joint_ids(sample), joints, properties
            )
            gpu.acquire(sample, latest=True)
            scan = cpu.measure(sample)
            if scan is not None:
                cpu_scan = scan[0]
    finally:
        for module in modules:
            module.close_sensor()
            module.dispose()
    (gpu_scan,) = sent.messages
    assert cpu_scan is not None
    assert isinstance(gpu_scan, PackedPointCloud2)
    assert gpu_scan.frame_id == cpu_scan.frame_id and gpu_scan.ts == cpu_scan.ts
    assert len(cpu_scan.points_f32()) // 3 > 1000
    keys = [
        scan.offset_times_u32().astype(np.int64) * 256 + scan.lines_u8()
        for scan in (gpu_scan, cpu_scan)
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


def _loaded(caster, world, excluded=(LIDAR_FRAME,)):
    caster.load(world, excluded)
    return caster


def _sweep_holding(sensor, caster, poses, ends):
    """A GPU sweep on ``caster`` holding the pushers' poses at sim 0 and ``ends`` (sim ns, Unix ns measured)."""
    counts = []
    sweep = GpuLidarSweep(sensor, counts.append)
    sweep.open(caster, STEP_NS)
    for sim_ns, wall_ns in ((0, 4_000_000_000), ends):
        sample = poses(sim_ns)
        sample.timestamp = unix_time(wall_ns)
        sweep.due(sample)
    # Only what a cast counts from here on.
    counts.clear()
    return sweep, counts


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_no_firings_skip_both_sweep_paths(world, poses):
    sensor = LidarConfig(
        LIDAR_FRAME, pattern=partial(AiryScan, 100), scan_hz=100, publish_truth=False
    )
    for caster in (GpuRaySceneRaycaster(), RaySceneRaycaster()):
        sweep, counts = _sweep_holding(sensor, _loaded(caster, world), poses, (0, 4_000_000_000))
        assert (sweep.gpu is not None) == isinstance(caster, GpuRaySceneRaycaster)
        try:
            assert sweep.cast(900_000_000) is None
            assert not counts
        finally:
            sweep.close()
            caster.close()


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_slow_scan_keeps_int64_until_acquisition_mapping(world, poses):
    # Five simulated seconds outrun uint32 nanoseconds; measured in two, they fit once mapped.
    sensor = LidarConfig(
        LIDAR_FRAME, pattern=partial(AiryScan, 5), scan_hz=0.2, motion_hz=0.2, publish_truth=False
    )
    caster = _loaded(GpuRaySceneRaycaster(), world)
    sweep, counts = _sweep_holding(sensor, caster, poses, (5_000_000_000, 6_000_000_000))
    try:
        assert sweep.gpu is not None
        scan = sweep.cast(0)
    finally:
        sweep.close()
        caster.close()
    assert scan is not None and not counts
    raw, truth = scan
    # sim2's sweep (the GPU's returns no truth cloud) cast it, its times mapped onto the measured two seconds.
    assert not isinstance(raw, PackedPointCloud2) and truth is not None
    assert len(raw.points_f32()) // 3 > 1000
    assert raw.offset_times_u32().max() <= 2_000_000_000 < 5_000_000_000


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_large_sweep_uses_motion_batches_when_it_exceeds_the_adapter_limit(world, poses):
    sensor = LidarConfig(
        LIDAR_FRAME,
        pattern=partial(AiryScan, 1),
        scan_hz=1 / 3,
        motion_hz=1 / 3,
        publish_truth=False,
    )
    # Small workgroups lower how many rays one dispatch casts below a three-second turn's.
    caster = _loaded(GpuRaySceneRaycaster(GpuLidarConfig(workgroup_size=32)), world)
    sweep, counts = _sweep_holding(sensor, caster, poses, (3_000_000_000, 7_000_000_000))
    try:
        steps, _ = AiryScan(1).steps(0, 3_000_000_000)
        assert steps.size * airy.BEAMS > sweep.gpu.max_sweep_rays
        scan = sweep.cast(0)
    finally:
        sweep.close()
        caster.close()
    assert scan is not None and not counts
    raw, truth = scan
    assert not isinstance(raw, PackedPointCloud2) and truth is not None
    assert len(raw.points_f32()) // 3 > 1000


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_a_gpu_scene_refuses_a_sample_of_another_scene(pushers):
    world, sample = pushers
    caster = _loaded(GpuRaySceneRaycaster(), world, ())
    try:
        other = copy.deepcopy(sample)
        other.model_revision = sample.model_revision + 1
        with pytest.raises(ValueError, match="does not match"):
            caster.scene_poses(other)
        # Its own scene's sample poses it.
        caster.scene_poses(sample)
    finally:
        caster.close()


@pytest.mark.self_hosted  # MuJoCo's native USD importer and a GPU with ray queries.
def test_packed_sweep_rejects_a_visible_mount(world, mujoco_usd):
    # The lidar link has no visual geometry; the carriage it rides on does.
    carriage = "world/world/left_mount/cartesian_pusher/base_link/carriage"
    caster = _loaded(GpuRaySceneRaycaster(), world, ())
    try:
        assert carriage in caster.seen_bodies
        sensor = LidarConfig(carriage, pattern=partial(AiryScan, 1), publish_truth=False)
        with pytest.raises(ValueError, match="leave it out"):
            GpuLidarSweep(sensor, lambda _: None).open(caster, STEP_NS)
    finally:
        caster.close()


def test_first_embree_download_has_a_writable_parent(tmp_path, mocker):
    mocker.patch.object(native.platform, "machine", return_value="x86_64")
    mocker.patch.object(native, "get_generated_data_dir", side_effect=lambda path: tmp_path / path)

    def download(url, archive):
        archive.write_bytes(b"invalid")

    mocker.patch.object(native.urllib.request, "urlretrieve", side_effect=download)
    with pytest.raises(RuntimeError, match="sha256"):
        native._embree_linux()


def test_arm_linux_has_no_embree_so_auto_moves_on(mocker):
    mocker.patch.object(native.platform, "machine", return_value="aarch64")
    download = mocker.patch.object(native.urllib.request, "urlretrieve")
    with pytest.raises(ImportError, match="aarch64"):
        native._embree_linux()
    download.assert_not_called()


def test_auto_probes_once_in_module_build(mocker):
    renderer = LidarRenderModule(lidars=("lidar",), lidar_backend="auto")
    try:
        probe = mocker.patch.object(
            lidar_render, "gpu_ray_scene_native", side_effect=RuntimeError("workgroup too large")
        )
        load = mocker.patch.object(lidar_render, "ray_scene_native")
        renderer.build()
        probe.assert_called_once()
        load.assert_called_once()
    finally:
        renderer.dispose()


def test_gpu_cargo_build_skips_an_existing_library(tmp_path, mocker):
    target = tmp_path / "gpu_ray_scene_target"
    library = target / "release" / f"lib{gpu_lidar.NAME}.so"
    library.parent.mkdir(parents=True)
    library.touch()
    mocker.patch.object(gpu_lidar, "get_generated_data_dir", return_value=target)
    mocker.patch.object(gpu_lidar, "global_config", GlobalConfig(build_native=False))
    run = mocker.patch.object(gpu_lidar.subprocess, "run")
    assert gpu_lidar._cargo_build() == library
    run.assert_not_called()


def test_gpu_cargo_build_native_forces_a_rebuild(tmp_path, mocker):
    target = tmp_path / "gpu_ray_scene_target"
    library = target / "release" / f"lib{gpu_lidar.NAME}.so"
    library.parent.mkdir(parents=True)
    library.touch()
    mocker.patch.object(gpu_lidar, "get_generated_data_dir", return_value=target)
    mocker.patch.object(gpu_lidar, "global_config", GlobalConfig(build_native=True))
    run = mocker.patch.object(gpu_lidar.subprocess, "run")
    assert gpu_lidar._cargo_build() == library
    run.assert_called_once()
