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

"""Real G1 geometry and GR00T weights through ordinary worker/transport lifecycle."""

from collections import defaultdict, deque
from contextlib import ExitStack
import math
import time
import uuid

import numpy as np
import pytest

from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.protocol.tf.tf import MultiTBuffer
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sim2 import (
    LIDAR,
    LIDAR_MODEL,
    unitree_g1_sim2,
)
from dimos.robot.unitree.g1.modules.sim2_policy import G1PolicyConfig, G1PolicyModule
from dimos.robot.unitree.g1.modules.sim2_scene import PELVIS, TORSO
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.description import compose_scene, scene_revision
from dimos.sim2.modules.sim import SimConfig, SimModule
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.sensors.camera.modules.camera import SimCameraModule
from dimos.sim2.sensors.lidar.body_poses import poses_by_id
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule
from dimos.sim2.state import (
    joint_names,
    joint_rows,
    measured_ns,
    named_world_state,
    unix_time,
)
from dimos.utils.testing.waiting import wait_until
from dimos.utils.usd_utils.pxr import load_pxr

pytestmark = pytest.mark.self_hosted

# GR00T's commands last as long as the simulator accepts, so a host stall cannot expire them mid-walk.
COMMAND_TTL_NS = SimConfig.model_fields["max_command_horizon_ns"].default
# The simulator's physics step, which a sample's sequence counts.
STEP_NS = SimConfig.model_fields["dt_ns"].default


@pytest.fixture
def deployed_g1_start():
    return time.time()


@pytest.fixture
def deployed_g1(tmp_path, monkeypatch, deployed_g1_start):
    # MuJoCo USD loads through load_pxr, so on Linux Drake loads before it.
    pytest.importorskip("pxr")
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path / "run"))
    blueprint = unitree_g1_sim2.global_config(zenoh_domain="sim2-g1-" + uuid.uuid4().hex).solidify()
    # Exercise the CLI configuration round-trip, including sensor factories.
    parsed = BlueprintConfigParser(blueprint).parse(
        overrides={"g1policymodule": {"command_ttl_ns": COMMAND_TTL_NS}}
    )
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
            # TF keeps every message, so the scan's start stays findable however long startup takes.
            samples[topic] = deque() if topic == "tf" else deque(maxlen=100)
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

    def healthy() -> bool:
        """Fail at once, instead of waiting forever, when physics or a sensor has faulted."""
        errors = (sim.status()["error"], camera.statistics()["error"], lidar.statistics()["error"])
        assert errors == ("", "", ""), errors
        return True

    wait_until(lambda: healthy() and sim.status()["sim_time_ns"] > 2_000_000_000, timeout=math.inf)
    wait_until(lambda: healthy() and camera.statistics()["acquisitions"] >= 3, timeout=math.inf)
    wait_until(lambda: healthy() and lidar.statistics()["acquisitions"] >= 3, timeout=math.inf)
    wait_until(
        lambda: healthy()
        and all(g1_measurements.values())
        and len(g1_measurements["actions"]) >= 2,
        timeout=math.inf,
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
        lambda: healthy()
        and any(
            transform.child_frame_id == "lidar_mount/mid360/lidar_link"
            for message in list(g1_measurements["tf"])
            for transform in message.transforms
        ),
        timeout=math.inf,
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
    acquired = measured_ns(latest) / NS_PER_SECOND
    # Public streams and the controller's commands share the physics owner's wall clock.
    assert all(deployed_g1_start <= sample.ts <= acquired for sample in samples)
    assert all(deployed_g1_start <= transform.ts <= acquired for transform in transforms)
    config = G1PolicyConfig()
    for action in actions:
        assert action.header.time_ns == action.apply_at_ns <= latest.header.time_ns
        assert action.apply_at_ns % config.period_ns == 0
        assert action.duration_ns == COMMAND_TTL_NS
    buffer = MultiTBuffer()
    buffer.receive_transform(*transforms)
    # The scan start is interpolated between observations; TF is published on some of them, every edge of one from the same observation, so the chain is looked up exactly at the TF that held when the scan started.
    lidar_stamps = [
        transform.ts for transform in transforms if transform.child_frame_id == raw.frame_id
    ]
    held = max(stamp for stamp in lidar_stamps if stamp <= raw.ts)
    assert any(stamp > raw.ts for stamp in lidar_stamps)
    assert buffer.get(TORSO, raw.frame_id, time_point=held, time_tolerance=0) is not None
    parents = defaultdict(set)
    for transform in transforms:
        parents[transform.child_frame_id].add(transform.frame_id)
    assert all(len(p) == 1 for p in parents.values()), dict(parents)
    assert parents["lidar_mount/mid360/lidar_link"] == {"lidar_mount/mid360"}
    assert parents["lidar_mount"] == {TORSO}
    assert parents["camera_mount/camera/camera_link"] == {"camera_mount/camera"}
    assert parents["camera_mount/usd_camera"] == {"camera_mount/camera/camera_link"}
    assert parents["camera_mount/camera_optical"] == {"camera_mount/usd_camera"}
    assert parents["imu_mount/imu/imu"] == {"imu_mount/imu"}
    before = sim.inspect()
    started = sim.status()["sim_time_ns"]
    before_inferences = policy.status()["inferences"]
    assert poses_by_id(before)[PELVIS].position.z > 0.68
    # This target clears the hip with the shoulder in its parked position.
    policy.arm_joint("g1/left_elbow_joint", 1.1)
    # Walk until 3 s of sim time have passed and the pelvis is 0.2 m ahead, then stop.
    policy.move(Twist(linear=Vector3(0.2, 0, 0)), duration=math.inf)

    def walked() -> bool:
        pelvis = poses_by_id(sim.inspect())[PELVIS].position
        assert pelvis.z > 0.68
        return pelvis.x - poses_by_id(before)[PELVIS].position.x > 0.2

    wait_until(
        lambda: healthy() and sim.status()["sim_time_ns"] > started + 3_000_000_000 and walked(),
        timeout=math.inf,
    )
    policy.move(Twist())
    after = sim.inspect()
    names, rows = joint_names(after), joint_rows(after)
    assert rows[
        names.index(next(n for n in names if n.endswith("/left_elbow_joint"))), 0
    ] == pytest.approx(1.1, abs=0.12)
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
        backend.load(scene, STEP_NS)
        lidar = SimLidarModule(
            scene=scene,
            usd=LIDAR_MODEL,
            instance_name="lidar_mount/lidar",
            sensor=LIDAR,
            lidar_backend="auto",
            sim_step_ns=STEP_NS,
        )
        cleanup.callback(lidar.dispose)
        lidar.build()
        lidar.open_sensor(scene)
        cleanup.callback(lidar.close_sensor)
        revision = scene_revision(scene)
        for tick in range(51):
            bodies = backend.read_bodies()
            state = named_world_state(
                WorldState(
                    # one second into the run
                    header=SampleHeader(
                        time_ns=NS_PER_SECOND + tick * STEP_NS,
                        sequence=NS_PER_SECOND // STEP_NS + tick,
                    ),
                    timestamp=unix_time(NS_PER_SECOND + tick * STEP_NS),
                    model_revision=revision,
                ),
                list(backend.body_ids),
                bodies,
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
