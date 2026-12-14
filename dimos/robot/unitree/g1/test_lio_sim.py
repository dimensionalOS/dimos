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

"""Independently verify the lidar-to-pelvis adapter on the compiled Dex plant."""

from contextlib import ExitStack

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.hardware.hardware_module import HardwareModule
from dimos.manipulation.planning.kinematics.pinocchio_ik import PinocchioFK
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.config import G1_JOINT_MODEL
from dimos.robot.unitree.g1.lio import (
    SENSOR,
    WAIST_JOINTS,
    pelvis_odometry,
    simulated_lidar_imu_mount,
)
from dimos.sim2.description import compose_usds
from dimos.sim2.devices import SimulatedRobotSpec, meeting
from dimos.sim2.livox import LivoxSim
from dimos.sim2.mujoco.names import resolve
from dimos.sim2.physics.mujoco import MujocoBackend

pytestmark = pytest.mark.self_hosted


def test_sensor_odometry_recovers_pelvis_through_moving_waist():
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={"backend": "mujoco", "policy": "holosoma_local", "scene": "kitchen_living"}
    )
    with ExitStack() as resources:
        parts = []
        for atom in blueprint.blueprints:
            if issubclass(atom.module, HardwareModule):
                part = atom.module(**atom.kwargs)
                resources.callback(part.stop)
                parts.append(part)
        world = compose_usds([(p.local_usd(), p.attached_to()) for p in parts])
        backend = MujocoBackend(
            world, [p.simulated_robot() for p in meeting(SimulatedRobotSpec, parts)]
        )
        resources.callback(backend.close)
        model, data = backend.model, backend.data
        root = model.body(
            resolve([model.body(i).name for i in range(model.nbody)], "main/pelvis")
        ).id
        sensor_name = next(p.imu_frame_id for p in parts if isinstance(p, LivoxSim))
        sensor_body = model.body(
            resolve([model.body(i).name for i in range(model.nbody)], sensor_name)
        ).id
        joint = model.body_jntadr[root]
        qadr, vadr = model.jnt_qposadr[joint], model.jnt_dofadr[joint]
        waist_ids = [model.joint(f"main/{n.partition('/')[2]}_joint").id for n in WAIST_JOINTS]
        mount = simulated_lidar_imu_mount()
        fk = PinocchioFK(
            G1_JOINT_MODEL.with_fixed_frame(
                SENSOR,
                "torso_link",
                xyz=tuple(mount.position),
                rpy=tuple(Rotation.from_quat(tuple(mount.orientation)).as_euler("xyz")),
            ),
            WAIST_JOINTS,
            "pelvis",
            (SENSOR,),
        )
        for seed in range(3):
            rng = np.random.default_rng(seed)
            data.qpos[qadr : qadr + 3] = [1.3, -0.5, 0.8]
            data.qpos[qadr + 3 : qadr + 7] = Rotation.from_euler("xyz", [0.2, -0.1, 0.7]).as_quat(
                scalar_first=True
            )
            data.qvel[vadr : vadr + 6] = [0.2, -0.1, 0.05, 0.1, 0.3, -0.2]
            q, dq = rng.uniform(-0.2, 0.2, 3), rng.uniform(-1.0, 1.0, 3)
            data.qpos[model.jnt_qposadr[waist_ids]] = q
            data.qvel[model.jnt_dofadr[waist_ids]] = dq
            mujoco.mj_forward(model, data)
            sensor_motion, pelvis_motion = np.zeros(6), np.zeros(6)
            mujoco.mj_objectVelocity(
                model, data, mujoco.mjtObj.mjOBJ_XBODY, sensor_body, sensor_motion, 1
            )
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, root, pelvis_motion, 1)
            sensor = Odometry(
                ts=seed + 1,
                frame_id="estimate",
                child_frame_id=sensor_name,
                pose=Pose(
                    position=data.xpos[sensor_body],
                    orientation=Rotation.from_quat(
                        data.xquat[sensor_body], scalar_first=True
                    ).as_quat(),
                ),
                twist=Twist(linear=sensor_motion[3:], angular=sensor_motion[:3]),
            )
            result = pelvis_odometry(
                sensor,
                fk.frame_poses(q.tolist(), (SENSOR,))[SENSOR],
                fk.frame_velocities(q.tolist(), dq.tolist(), (SENSOR,))[SENSOR],
                "pelvis",
            )
            np.testing.assert_allclose(tuple(result.position), data.xpos[root], atol=2e-6)
            error = Rotation.from_quat(tuple(result.orientation)).inv() * Rotation.from_quat(
                data.xquat[root], scalar_first=True
            )
            assert error.magnitude() < 2e-6
            np.testing.assert_allclose(tuple(result.linear_velocity), pelvis_motion[3:], atol=2e-6)
            np.testing.assert_allclose(tuple(result.angular_velocity), pelvis_motion[:3], atol=2e-6)
