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

import mujoco
import numpy as np
import pytest

from dimos.sim2.state import (
    ANGULAR_ACCELERATION,
    ANGULAR_VELOCITY,
    LINEAR_ACCELERATION,
    body_values,
)


def test_placing_a_body_preserves_physics_time(backend):
    backend.step()
    backend.place("world/world/box_mount/box/box", (0, 0, 2, 0, 0, 0, 1))
    assert backend.data.time == pytest.approx(0.002)


def test_free_fall_motion_contains_gravity(backend):
    backend.place("world/world/box_mount/box/box", (0, 0, 2, 0, 0, 0, 1))
    motion = body_values(backend.read_bodies())[
        backend.body_ids.index("world/world/box_mount/box/box")
    ]
    assert motion[LINEAR_ACCELERATION] == pytest.approx([0, 0, -9.81], abs=1e-8)
    assert np.linalg.norm(motion[LINEAR_ACCELERATION]) > 9


def test_offset_frame_acceleration_includes_rotation(backend):
    joint = backend.model.joint("world/world/door_mount/door/joints/hinge")
    dof = joint.dofadr[0]
    backend.data.qvel[dof] = 2
    backend.data.qfrc_applied[dof] = 1
    mujoco.mj_forward(backend.model, backend.data)
    angular_acceleration = backend.data.qacc[dof]
    motion = body_values(backend.read_bodies())[
        backend.body_ids.index("world/world/door_mount/door/base/panel/imu")
    ]
    assert motion[ANGULAR_VELOCITY] == pytest.approx([0, 0, 2])
    assert motion[LINEAR_ACCELERATION] == pytest.approx(
        [-4 * 0.225, angular_acceleration * 0.225, 0], abs=1e-8
    )
    assert motion[ANGULAR_ACCELERATION] == pytest.approx([0, 0, angular_acceleration], abs=1e-8)


def test_complete_rows_match_native_queries_for_world_and_robot_welds(backend):
    model, data = backend.model, backend.data
    model.opt.gravity[:] = [1.0, -0.5, -9.0]
    data.qvel[:] = np.linspace(-0.06, 0.06, model.nv)
    mujoco.mj_forward(model, data)
    result = body_values(backend.read_bodies())
    assert len(result) == model.nbody - 1
    assert (model.body_weldid[1:] == 0).any()
    assert ((model.body_weldid[1:] != 0) & (model.body_jntnum[1:] == 0)).any()
    for body, row in enumerate(result, start=1):
        velocity, acceleration = np.empty(6), np.empty(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, velocity, 0)
        mujoco.mj_objectAcceleration(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, acceleration, 0)
        np.testing.assert_array_equal(row[:3], data.xpos[body])
        np.testing.assert_array_equal(row[7:13], np.r_[velocity[3:], velocity[:3]])
        np.testing.assert_array_equal(
            row[13:], np.r_[acceleration[3:] + model.opt.gravity, acceleration[:3]]
        )
