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

"""Real G1 geometry and GR00T weights through ordinary worker/transport lifecycle."""

from collections import defaultdict, deque
from contextlib import ExitStack
import time
import uuid

import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.protocol.tf.tf import MultiTBuffer
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sim2 import (
    LIDAR,
    LIDAR_MODEL,
    unitree_g1_sim2,
)
from dimos.robot.unitree.g1.modules.sim2_policy import G1PolicyConfig, G1PolicyModule
from dimos.robot.unitree.g1.modules.sim2_scene import BOX, PELVIS, TORSO
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.physics.interface import capture
from dimos.sim2.projection import property_row
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.state import entity_paths, wall_time_ns
from dimos.sim2.utils.poses import poses_by_id
from dimos.utils.testing.waiting import wait_until

pytestmark = pytest.mark.self_hosted


@pytest.fixture
def deployed_g1_start():
    return time.time()


@pytest.fixture
def deployed_g1(tmp_path, monkeypatch, deployed_g1_start):
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    blueprint = unitree_g1_sim2.global_config(zenoh_domain="sim2-g1-" + uuid.uuid4().hex).solidify()
    # Exercise the CLI configuration round-trip, including sensor factories.
    parsed = BlueprintConfigParser(blueprint).parse()
    deployment = ModuleCoordinator.build(blueprint, parsed_config=parsed)
    try:
        yield deployment
    finally:
        deployment.stop()


@pytest.fixture
def g1_measurements(deployed_g1):
    samples = {}
    with ExitStack() as cleanup:
        for topic, message in (
            ("actions", SimActions),
            ("camera_mount/camera_info", CameraInfo),
            ("global_map", PointCloud2),
            ("lidar_raw", PointCloud2),
            ("pointcloud", PointCloud2),
            ("imu", Imu),
            ("joint_state", JointState),
            ("tf", TFMessage),
        ):
            # Keep the high-rate moving edges and static mounts through
            # renderer startup and the first map integration.
            samples[topic] = deque(maxlen=1000 if topic == "tf" else 100)
            transport = deployed_g1.transports[(topic, message)]
            cleanup.callback(transport.stop)
            cleanup.callback(transport.subscribe(samples[topic].append))
        yield samples


def test_g1_walks_and_moves_an_arm_with_standard_sensor_messages(
    deployed_g1, g1_measurements, deployed_g1_start
):
    sim = deployed_g1.get_instance(SimModule)
    policy = deployed_g1.get_instance(G1PolicyModule)
    camera = deployed_g1.get_instance(SimCameraModule)
    lidar = deployed_g1.get_instance(SimLidarModule)
    start_ns = wall_time_ns(sim.inspect())
    wait_until(lambda: sim.status()["time_ns"] > start_ns + 2_000_000_000, timeout=40)
    wait_until(lambda: camera.statistics()["acquisitions"] >= 3, timeout=20)

    def scans_ready():
        stats = lidar.statistics()
        assert not stats["error"], stats
        return stats["acquisitions"] >= 3

    wait_until(scans_ready, timeout=20, message=str(lidar.statistics()))
    wait_until(
        lambda: all(g1_measurements.values()) and len(g1_measurements["actions"]) >= 2,
        timeout=40,
    )
    cloud = g1_measurements["global_map"][-1]
    assert len(cloud) > 300
    assert cloud.frame_id == "world"
    assert g1_measurements["pointcloud"]
    assert cloud.ts is not None
    raw = g1_measurements["lidar_raw"][-1]
    assert raw.frame_id == "lidar_mount/mid360/lidar_link"
    assert set(np.unique(raw.lines_u8())) == {0, 1, 2, 3}
    assert g1_measurements["imu"][-1].frame_id == "imu_mount/imu/imu"
    wait_until(
        lambda: any(
            transform.child_frame_id == "lidar_mount/mid360/lidar_link"
            for message in list(g1_measurements["tf"])
            for transform in message.transforms
        ),
        timeout=30,
    )
    transforms = [
        transform for message in list(g1_measurements["tf"]) for transform in message.transforms
    ]
    samples = (
        cloud,
        raw,
        g1_measurements["imu"][-1],
        g1_measurements["joint_state"][-1],
        g1_measurements["camera_mount/camera_info"][-1],
    )
    actions = list(g1_measurements["actions"])
    latest = sim.inspect()
    acquired = wall_time_ns(latest) / 1e9
    # Static TF is republished on the host clock. Moving edges use acquisition time.
    assert all(deployed_g1_start <= sample.ts <= acquired for sample in samples)
    received = time.time()
    assert all(deployed_g1_start <= transform.ts <= received for transform in transforms)
    for frame in (PELVIS, TORSO, BOX):
        stamps = {t.ts for t in transforms if t.child_frame_id == frame}
        assert len(stamps) > 1 and max(stamps) <= acquired
    config = G1PolicyConfig()
    for action in actions:
        assert {cmd.joint_id for cmd in action.joint_commands} == {
            j.entity_id for j in latest.joints
        }
        assert wall_time_ns(action) == action.apply_at_ns <= wall_time_ns(latest)
        assert wall_time_ns(action) % config.period_ns == 0
        assert action.duration_ns == config.command_ttl_ns
    buffer = MultiTBuffer()
    buffer.receive_transform(*transforms)
    assert buffer.get(TORSO, raw.frame_id, time_point=raw.ts, time_tolerance=0.1) is not None
    parents = defaultdict(set)
    for transform in transforms:
        parents[transform.child_frame_id].add(transform.frame_id)
    assert all(len(p) == 1 for p in parents.values()), dict(parents)
    assert parents[PELVIS] == {"world/g1_29dof_rev_1_0/Geometry"}
    assert parents[BOX] == {"world/box_mount"}
    assert parents["lidar_mount/mid360/lidar_link"] == {"lidar_mount/mid360"}
    assert parents["lidar_mount"] == {TORSO}
    assert parents["camera_mount/camera/camera"] == {"camera_mount/camera"}
    assert parents["imu_mount/imu/imu"] == {"imu_mount/imu"}
    before = sim.inspect()
    before_inferences = policy.status()["inferences"]
    assert poses_by_id(before)[PELVIS].position.z > 0.68
    # This target clears the hip with the shoulder in its parked position.
    policy.arm_joint("g1/left_elbow_joint", 1.1)
    policy.move(Twist(linear=Vector3(0.2, 0, 0)), duration=20)
    wait_until(lambda: sim.status()["time_ns"] > wall_time_ns(before) + 3_000_000_000, timeout=40)
    after = sim.inspect()
    paths = entity_paths(after)
    policy.move(Twist(), duration=1)
    assert poses_by_id(after)[PELVIS].position.z > 0.68
    assert poses_by_id(after)[PELVIS].position.x - poses_by_id(before)[PELVIS].position.x > 0.2
    elbow = next(j for j in after.joints if paths[j.entity_id].endswith("/left_elbow_joint"))
    assert elbow.position == pytest.approx(1.1, abs=0.12)
    assert poses_by_id(sim.inspect())[PELVIS].position.z > 0.68
    assert (
        sim.status()["error"] == camera.statistics()["error"] == lidar.statistics()["error"] == ""
    )
    assert policy.status()["inferences"] > before_inferences


def test_g1_mid360_mount_observes_the_floor_instead_of_its_head(deployed_g1, tmp_path):
    scene = compose_scene(
        [
            deployed_g1.get_instance(d.instance_name)
            for d in deployed_g1.list_modules()
            if "attached_to" in d.rpc_names
        ]
    )
    with ExitStack() as cleanup:
        backend = MujocoBackend()
        cleanup.callback(backend.close)
        backend.load(scene, 2_000_000)
        lidar = SimLidarModule(
            scene=scene,
            usd=LIDAR_MODEL,
            instance_name="lidar_mount/lidar",
            sensor=LIDAR,
            lidar_backend="auto",
        )
        cleanup.callback(lidar.dispose)
        lidar.open_sensor(scene)
        cleanup.callback(lidar.close_sensor)
        revision = scene_revision(scene)
        for tick in range(51):
            state = capture(
                backend, tick, revision, acquired_at_wall_ns=1_000_000_000 + tick * 2_000_000
            )
            scan = lidar.measure(state)
        assert scan is not None
        raw, world = scan
        assert raw.ts == world.ts == 1.0
        floor = world.points_f32()[np.abs(world.points_f32()[:, 2]) < 0.05]
        assert len(floor) > 700
        assert np.ptp(floor[:, 0]) > 4
        assert np.ptp(floor[:, 1]) > 4
        assert np.median(raw.points_f32()[:, 2]) > 0


@pytest.mark.parametrize("imu_first", [True, False])
def test_g1_pairs_out_of_order_samples_only_within_the_command_window(request, mocker, imu_first):
    policy = G1PolicyModule()
    request.addfinalizer(policy.dispose)
    compute = mocker.patch.object(policy, "compute", return_value=None)
    first, second = (Imu, JointState) if imu_first else (JointState, Imu)
    policy._receive(first(ts=0.02))
    policy._receive(first(ts=0.04))
    policy._receive(second(ts=0.025))
    compute.assert_not_called()
    policy._receive(second(ts=0.02))
    policy._receive(second(ts=0.04))
    assert [(j.ts, i.ts) for (j, i), _ in compute.call_args_list] == [(0.02, 0.02), (0.04, 0.04)]
    policy._receive(first(ts=0.06))
    policy._receive(first(ts=0.16))
    policy._receive(second(ts=0.06))
    assert compute.call_count == 2


async def test_g1_addresses_actions_with_the_simulators_joint_ids(request):
    policy = G1PolicyModule()
    request.addfinalizer(policy.stop)
    policy.build()
    paths = policy._joint_paths
    joints = JointState(
        ts=0.02, name=list(paths), position=[0.0] * len(paths), velocity=[0.0] * len(paths)
    )
    imu = Imu(ts=0.02)
    assert policy.compute(joints, imu) is None
    ids = list(range(1, len(paths) + 1))
    table = [property_row(i, "path", path) for i, path in zip(ids, paths, strict=True)]
    await policy.handle_observations(
        WorldState(cbor_observations_length=len(table), cbor_observations=table[::-1])
    )
    action = policy.compute(joints, imu)
    assert [cmd.joint_id for cmd in action.joint_commands] == ids
