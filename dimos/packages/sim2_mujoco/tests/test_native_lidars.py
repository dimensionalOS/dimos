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

"""The native lidars (sim2_lidar, sim2_l1) and cameras (test_native_cameras.py) run against a real MuJoCo world stepping beside them: the toy dog standing in the test room, the sensor on one of its mounts."""

from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
import threading
import time
from typing import Any
import uuid

import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

# Each builds its native binary with nix, and the Mid-360's scan pattern is a data archive.
pytestmark = pytest.mark.self_hosted

# The scene frame the dog mounts on, and its heading; the world holds its base 0.3 m above it.
SPOT_XY, SPOT_YAW = (2.0, 1.0), np.pi / 2
STANDING_Z = 0.3
# The scene's frame the dog mounts on, and so the dog's namespace.
DOG = "scene/dog"
# The dog's frames a sensor mounts on (its raw USD names them by prim path), each the namespace of what mounts there.
LIDAR_MOUNT = f"{DOG}/toy/Geometry/base/head/lidar"
L1_MOUNT = f"{DOG}/toy/Geometry/base/l1"
L1_UP_MOUNT = f"{DOG}/toy/Geometry/base/l1_up"
# Wall seconds each sensor runs: a few sweeps at 10 Hz.
RUN_S = 1.5


def _world_usd(sensor: Any, mount: str) -> str:
    """The test room with the dog standing at its spot and ``sensor``'s USD (served over its hardware_file streams, as in a running blueprint) at ``mount``."""
    from dimos.core.transport_factory import make_transport
    from dimos.msgs.files.File import File
    from dimos.msgs.std_msgs.String import String
    from dimos.packages.sim2.protocols.hardware_file_client import hardware_file_topics
    from dimos.packages.sim2.protocols.sim import compose_usds, fetched_usd
    from dimos.packages.sim2.tests.toy import TOY
    from dimos.robot.assets.model import UsdModel
    from dimos.utils.usd_utils.layers import usd_under_namespace

    scene = Path(__file__).parents[2] / "sim2" / "modules" / "view_sensor" / "assets" / "scene.usda"
    room = scene.read_text().replace(
        'def Scope "Geometry"',
        f'def Xform "dog" {{\ndouble3 xformOp:translate = ({SPOT_XY[0]}, {SPOT_XY[1]}, 0)\n'
        f"double3 xformOp:rotateXYZ = (0, 0, {np.degrees(SPOT_YAW)})\n"
        'uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]\n}\n'
        'def Scope "Geometry"',
        1,
    )
    request_topic, response_topic = hardware_file_topics(sensor.namespace)
    sensor.hardware_file_request.transport = make_transport(request_topic, String)
    sensor.hardware_file_response.transport = make_transport(response_topic, File)
    sensor.provide_hardware_files()
    dog = UsdModel.from_file(TOY)
    return compose_usds(
        [
            (room, None),
            (usd_under_namespace(dog.usd, DOG), DOG),
            (fetched_usd(sensor.namespace), mount),
        ]
    ).usd


@dataclass
class Run:
    """What a native sensor sent while the world stepped beside it, and each frame the world sent."""

    published: dict[str, list[Any]] = field(default_factory=dict)
    frames: list[Any] = field(default_factory=list)


def _run(sensor: Any, world_usd: str, *, off_wall_s: float = 0.0, neck: float = 0.0) -> Run:
    """Run ``sensor``'s process for RUN_S wall seconds beside a world of ``world_usd`` (MuJoCo's compiled shapes) that holds the dog standing at its spot, its neck turning to ``neck``, each frame stamped ``off_wall_s`` off wall time."""
    from dimos.core.transport_factory import make_transport, rpc_backend
    from dimos.packages.sim2.modules.l1.module import rider_odometry
    from dimos.packages.sim2.modules.view_sensor.world_shapes import SHAPES
    from dimos.packages.sim2.protocols.scene import layer_file
    from dimos.packages.sim2.protocols.sim import (
        GRAVITY,
        ODOM_FRAME,
        ROBOT,
        SimulatedRobot,
        WorldWriter,
    )
    from dimos.packages.sim2.tests.toy import TOY
    from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2_mujoco.modules.mujoco.test_backend import PACING
    from dimos.robot.assets.model import UsdModel

    robot = SimulatedRobot(DOG, UsdModel.from_file(TOY), odom_frame=f"{DOG}/odom")
    physics = MujocoBackend(UsdModel.from_layer(world_usd), [robot], **PACING, cache_world=False)
    # The world's frames are scripted, so the dog stands just where the test says (its base, in its own USD, hangs 9 m off its mount).
    world = WorldWriter()
    world.add("world", **{SHAPES: str(physics.shapes), GRAVITY: [0.0, 0.0, -9.81]})
    world.add(DOG, **{ROBOT: True, ODOM_FRAME: f"{DOG}/odom"})
    world.add(f"{DOG}/neck")
    standing = [*SPOT_XY, STANDING_Z, 0.0, 0.0, np.sin(SPOT_YAW / 2), np.cos(SPOT_YAW / 2)]
    still = [0.0] * 6
    # Each run's topics under a prefix of its own.
    prefix = f"/{uuid.uuid4().hex[:6]}"
    for name, stream in {**sensor.inputs, **sensor.outputs, **sensor.ios}.items():
        stream.transport = make_transport(f"{prefix}/{name}", stream.type)
    run = Run({name: [] for name in sensor.outputs})
    listeners = []
    for name in sensor.outputs:
        listener = make_transport(f"{prefix}/{name}", sensor.outputs[name].type)
        listener.subscribe(run.published[name].append)
        listeners.append(listener)
    world_topic = make_transport(f"{prefix}/world_observations", sensor.world_observations.type)
    # The test hands the process the world itself, as its wrapper does from the world's rpcs.
    sensor._join_world = lambda: None
    stepping = threading.Event()
    started = time.monotonic()

    def step() -> None:
        while not stepping.is_set():
            elapsed = time.monotonic() - started
            world.body_state(DOG, standing, still, still)
            world.joint(f"{DOG}/neck", neck * min(elapsed / RUN_S, 1.0), 0.0, 0.0)
            world.start_ns = time.time_ns() - round(elapsed * 1e9) + round(off_wall_s * 1e9)
            frame = world.end_frame(elapsed)
            run.frames.append(frame)
            world_topic.publish(frame)
            time.sleep(physics.timestep)

    client = rpc_backend()()
    client.start()
    stepper = threading.Thread(target=step, daemon=True)
    try:
        sensor.build()
        client.call_sync(f"{sensor._rpc_address}/start", ((), {}))
        stepper.start()
        while not run.frames:
            time.sleep(physics.timestep)
        snapshot = world.snapshot()
        if "camera_info" in sensor.outputs:
            sensor.load_world(snapshot, str(layer_file(world_usd, "test-world")))
        elif "imu" in sensor.outputs:
            sensor.load_world(snapshot, *physics.frame_on_body(sensor.imu_frame_id))
        else:
            sensor.load_world(snapshot, *rider_odometry(world_usd, snapshot, sensor.frame_id))
        time.sleep(RUN_S)
    finally:
        stepping.set()
        if stepper.is_alive():
            stepper.join()
        client.stop()
        sensor.stop()
        physics.close()
        for transport in [*listeners, world_topic]:
            transport.stop()
    return run


@pytest.fixture
def livox() -> Iterator[Any]:
    from dimos.packages.sim2.modules.livox.module import LivoxSim

    # On the dog's back, fixed to its base, whose body state the world sends.
    sensor = LivoxSim(
        instance_name=f"{L1_UP_MOUNT}/livox",
        attached_to="l1_up",
        stamp_tolerance=1.0,
        imu_stamp_tolerance=1.0,
    )
    yield sensor
    sensor.stop()


def test_a_lidar_in_its_housing_sees_past_it_and_its_imu_reads_gravity(livox: Any) -> None:
    run = _run(livox, _world_usd(livox, L1_UP_MOUNT))
    clouds, readings = run.published["lidar"], run.published["imu"]
    assert clouds and all(len(cloud.as_numpy()[0]) > 0 for cloud in clouds)
    assert {cloud.frame_id for cloud in clouds} == {livox.frame_id}
    # Nothing of its own housing, the 6.5 cm box around its frame.
    nearest = min(np.linalg.norm(cloud.as_numpy()[0], axis=1).min() for cloud in clouds)
    assert nearest > 0.1
    # The dog stands still, so its IMU reads gravity's reaction alone.
    assert readings and {reading.frame_id for reading in readings} == {livox.imu_frame_id}
    assert all(
        np.linalg.norm(r.linear_acceleration.to_numpy()) == pytest.approx(9.81, abs=0.05)
        for r in readings[len(readings) // 2 :]
    )


def test_a_world_off_wall_time_gets_nothing_sent(livox: Any) -> None:
    run = _run(livox, _world_usd(livox, L1_UP_MOUNT), off_wall_s=-10.0)
    assert run.frames
    assert run.published["lidar"] == [] and run.published["imu"] == []


def test_each_noiseless_sweep_is_the_one_the_python_twin_cast() -> None:
    """Each noiseless native sweep is the cloud MujocoView and SimLidar cast from the same frames, the neck turning so the head the lidar rides moves on a joint; noiseless, since SimLidar draws its dropout and noise from numpy."""
    import dataclasses

    from dimos.packages.sim2.modules.livox.module import LivoxSim, LivoxSimConfig
    from dimos.packages.sim2.modules.view_sensor.sensor_mount import SensorMount
    from dimos.packages.sim2.modules.view_sensor.sensor_world import rotation_matrix
    from dimos.packages.sim2.modules.view_sensor.view import MujocoView
    from dimos.packages.sim2.protocols.scene import layer_file
    from dimos.packages.sim2.protocols.sim import WorldMirror
    from dimos.simulation.sensors.lidar import SimLidar

    class NoiselessConfig(LivoxSimConfig):
        def sim_lidar(self) -> SimLidar:
            lidar = super().sim_lidar()
            certain = tuple(1.0 for _ in lidar.returns.incidence_p_return)
            returns = dataclasses.replace(
                lidar.returns, noise_floor_m=0.0, noise_per_m=0.0, incidence_p_return=certain
            )
            return dataclasses.replace(lidar, returns=returns)

    class NoiselessLivox(LivoxSim):
        config: NoiselessConfig

    livox = NoiselessLivox(
        instance_name=f"{LIDAR_MOUNT}/livox",
        attached_to="lidar",
        stamp_tolerance=1.0,
        imu_stamp_tolerance=1.0,
    )
    world_usd = _world_usd(livox, LIDAR_MOUNT)
    run = _run(livox, world_usd, neck=0.6)
    clouds = run.published["lidar"]
    assert clouds
    site, config = livox.frame_id, livox.config
    view = MujocoView(layer_file(world_usd, "toy-world"), [DOG], SensorMount("lidar", site, site))
    lidar = dataclasses.replace(
        config.sim_lidar(), raycaster=view.raycaster(config.geom_groups, mounted_at=site)
    )
    mirror, frames = WorldMirror(), iter(run.frames)
    for cloud in clouds:
        # The world as the sensor read it: every frame up to the one it is stamped with (to the nanosecond its header keeps).
        while mirror.ts < round(cloud.ts * 1e9) - 1:
            mirror.apply(next(frames))
        view.update(mirror)
        position, orientation = view.pose(site)
        expected = lidar.cast(
            position,
            rotation_matrix(orientation),
            int(config.point_rate / config.rate_hz),
            config.keep_every,
        )
        assert np.array_equal(cloud.as_numpy()[0], expected)


def test_an_l1_maps_in_the_odometry_of_the_robot_it_rides() -> None:
    from dimos.packages.sim2.modules.l1.module import SimL1

    clouds = {}
    for mount, attached_to in ((L1_MOUNT, "l1"), (L1_UP_MOUNT, "l1_up")):
        l1 = SimL1(instance_name=f"{mount}/l1", attached_to=attached_to, stamp_tolerance=1.0)
        try:
            run = _run(l1, _world_usd(l1, mount))
        finally:
            l1.stop()
        clouds[attached_to] = run.published["lidar"][-1]
    cell = l1.config.cell
    points, _ = clouds["l1"].as_numpy()
    floor = points[points[:, 2] < cell]
    assert clouds["l1"].frame_id == f"{DOG}/odom"
    assert len(floor) > 0 and np.abs(floor[:, 2]).max() <= cell
    assert np.abs(floor[:, :2].mean(axis=0)).max() < 0.5, (
        "the floor is mapped around the odom origin"
    )
    # Looking up, it maps none of the robot: the head sits 0.3 m ahead of and 0.5 m up from the odom origin.
    points, _ = clouds["l1_up"].as_numpy()
    near_the_head = np.linalg.norm(points - np.array([0.3, 0.0, 0.5]), axis=1) < 2 * cell
    assert len(points) > 0 and not near_the_head.any(), "the L1 mapped the dog's own head"
