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

import asyncio
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco")
# Uses the full published G1 USD and meshes.
pytestmark = pytest.mark.self_hosted

from dimos.control.sonic.sonic_pipeline import DEFAULT_ANGLES_DDS, SONIC_KD, SONIC_KP
from dimos.control.tasks.g1_groot_wbc_task.g1_groot_wbc_task import (
    G1_GROOT_KD,
    G1_GROOT_KP,
)
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.body_sim import G1_BODY, G1_IMU, G1_ODOM_TF, G1BodySim
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.sim2.description import compose_usds, fetched_usd
from dimos.sim2.odom_tf import OdomTf
from dimos.sim2.physics.drives import usd_drives
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.test_projection import acquisition
from dimos.utils.usd_utils.frames import applies_api
from dimos.utils.usd_utils.pxr import frame_name, layer_from, load_pxr

SCENE = Path(__file__).parents[3] / "sim2" / "mujoco" / "assets" / "scene.usda"
MOUNT = "scene/g1"
MOUNT_XYZ = (1.0, -2.0, 0.5)
MOUNT_YAW = 0.7


@pytest.fixture
def g1(request) -> Any:
    body = G1BodySim(
        attached_to="g1", instance_name=f"{MOUNT}/G1BodySim", **getattr(request, "param", {})
    )
    yield body
    body.stop()


def _providing_hardware_files(module: Any) -> str:
    """Wire ``module``'s hardware_file streams to the topics a blueprint gives them and answer on them; its namespace."""
    from dimos.core.transport_factory import make_transport
    from dimos.hardware.hardware_file_client import hardware_file_topics
    from dimos.msgs.files.File import File
    from dimos.msgs.std_msgs.String import String

    request_topic, response_topic = hardware_file_topics(module.namespace)
    module.hardware_file_request.transport = make_transport(request_topic, String)
    module.hardware_file_response.transport = make_transport(response_topic, File)
    module.provide_hardware_files()
    return str(module.namespace)


def test_its_usd_drives_every_joint_and_its_mounts_and_pelvis_imu_are_isaac_sim_sites(
    g1: G1BodySim,
) -> None:
    usd = g1.config.usd
    assert set(usd_drives(usd.usd, usd.asset_root, key=frame_name)) == {
        G1BodySim.usd_joint(name) for name in G1_JOINT_NAMES
    }
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd.usd, "a robot", usd.asset_root))
    for frame in [*G1BodySim.mounts, G1_IMU]:
        assert applies_api(stage.GetPrimAtPath(f"/{frame}"), "IsaacSiteAPI"), frame
    assert set(G1BodySim.mounts) <= g1.tf_usd.frame_names()
    assert g1.frame.lidar == f"{MOUNT}/lidar"
    assert g1.frame.camera == f"{MOUNT}/camera"
    # The IMU site sits below the pelvis origin, unturned, as the vendored MJCF puts it.
    imu_in_body = g1._imu_in_body
    assert np.allclose(imu_in_body[:3, :3], np.eye(3))
    assert imu_in_body[2, 3] < 0
    assert np.linalg.norm(imu_in_body[:3, 3]) < 0.2


def test_its_mount_holds_its_odom_and_the_odom_tf_its_body_with_the_pelvis_above_the_mount(
    g1: G1BodySim,
) -> None:
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    static = {(t.frame_id, t.child_frame_id) for t in g1.static_transforms()}
    assert (MOUNT, g1.attach_frame) in static
    assert not any(child == g1.body_frame for _, child in static), sorted(static)
    # Point-LIO puts its namespace in front of its frame_id itself.
    assert g1.attach_frame == f"{MOUNT}/{G1_ODOM_TF['tf_frames_local']['odom']}"
    odom_tf = OdomTf(instance_name=f"{MOUNT}/OdomTf", **G1_ODOM_TF)
    try:
        assert odom_tf.tf_edge_ids == {(g1.attach_frame, g1.body_frame)}
    finally:
        odom_tf.stop()

    x, y, z = MOUNT_XYZ
    scene = SCENE.read_text().replace(
        'def Scope "Geometry"',
        f'def Xform "g1" {{\ndouble3 xformOp:translate = ({x}, {y}, {z})\n'
        f"double3 xformOp:rotateXYZ = (0, 0, {math.degrees(MOUNT_YAW)})\n"
        'uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]\n}\n'
        'def Scope "Geometry"',
        1,
    )
    world = compose_usds([(scene, None), (fetched_usd(_providing_hardware_files(g1)), MOUNT)])
    backend = MujocoBackend(world, [g1.simulated_robot()])
    g1._world.apply(backend.frame())
    base = g1._world.entity(g1.namespace)
    assert base is not None and base.pose is not None and base.velocity is not None
    odom = g1.odometry(base.pose, base.velocity, 0.0)
    odom_pelvis = Transform.from_pose(g1.body_frame, odom.to_pose_stamped()).to_matrix()
    mount = np.eye(4)
    mount[:3, 3] = MOUNT_XYZ
    c, s = math.cos(MOUNT_YAW), math.sin(MOUNT_YAW)
    mount[:2, :2] = [[c, -s], [s, c]]
    # MuJoCo names a robot's body by its namespace and the prim path's last segment.
    pelvis = backend.data.xpos[backend.model.body(f"{MOUNT}/{G1_BODY.rpartition('/')[2]}").id]
    # tf: the mount holds odom by identity, so mount @ odom is where the pelvis is.
    assert (mount @ odom_pelvis)[:3, 3] == pytest.approx(pelvis, abs=1e-4)
    assert odom.z == pytest.approx(0.793, abs=1e-4)
    assert odom.frame_id == g1.attach_frame


def test_a_position_command_drives_its_joints_with_groot_s_gains_once_the_world_shows_it(
    g1: G1BodySim,
) -> None:
    knee = G1_JOINT_NAMES.index("g1/left_knee")
    command = JointState(name=[G1_JOINT_NAMES[knee]], position=[0.3])
    sent: list[Any] = []
    g1.actions.publish = sent.append  # type: ignore[method-assign,assignment]
    asyncio.run(g1.handle_position_command(command))
    assert sent == []
    g1._world.apply(
        acquisition(
            1.0,
            {MOUNT: (0, 0, 1, 0, 0, 0, 1)},
            robots=(MOUNT,),
            joints={f"{MOUNT}/left_knee_joint": 0.0},
        )
    )
    asyncio.run(g1.handle_position_command(command))

    assert len(sent) == 1
    assert sent[0].apply_at_ns == 1_000_000_000
    rows = {row.interface_name: row for row in sent[0].joint_commands}
    assert all(list(row.joint_names) == [f"{MOUNT}/left_knee_joint"] for row in rows.values())
    assert {k: list(row.values) for k, row in rows.items()} == {
        "position": [0.3],
        "velocity": [0.0],
        "effort": [0.0],
        "kp": [G1_GROOT_KP[knee]],
        "kd": [G1_GROOT_KD[knee]],
    }


@pytest.mark.parametrize("g1", [{"kp": tuple(SONIC_KP), "kd": tuple(SONIC_KD)}], indirect=True)
def test_sonic_motor_and_position_routes_produce_identical_physics_commands(g1, mocker):
    sent = []
    mocker.patch.object(g1.actions, "publish", side_effect=sent.append)
    names = [f"{MOUNT}/{g1.usd_joint(name)}" for name in G1_JOINT_NAMES]
    g1._world.apply(
        acquisition(
            1.0, {MOUNT: (0, 0, 1, 0, 0, 0, 1)}, robots=(MOUNT,), joints=dict.fromkeys(names, 0.0)
        )
    )
    positions = DEFAULT_ANGLES_DDS.tolist()

    asyncio.run(g1.handle_position_command(JointState(name=G1_JOINT_NAMES, position=positions)))
    asyncio.run(g1.handle_motor_command(MotorCommandArray(q=positions, kp=SONIC_KP, kd=SONIC_KD)))

    assert len(sent) == 2
    assert sent[0].header.sequence < sent[1].header.sequence
    for message in sent:
        assert all(list(row.joint_names) == names for row in message.joint_commands)
        assert {row.interface_name: list(row.values) for row in message.joint_commands} == {
            "position": positions,
            "velocity": [0.0] * 29,
            "effort": [0.0] * 29,
            "kp": list(SONIC_KP),
            "kd": list(SONIC_KD),
        }


def test_its_static_tf_goes_out_through_its_checked_tf_port(
    g1: G1BodySim, monkeypatch: pytest.MonkeyPatch
) -> None:
    from dimos.core.stream import IO

    monkeypatch.setattr(IO, "publish", lambda _port, msg: None)
    # Every edge it republishes, the mount holding its odometry frame included, is one it declares.
    g1._create_tfbuffer(None).publish(*g1.static_transforms(ts=0.0))
    assert (g1.namespace, g1.attach_frame) in g1.tf_edge_ids
