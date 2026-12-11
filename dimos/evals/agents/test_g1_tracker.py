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

"""Policy inputs use the moving pelvis link, not its offset inertial frame."""

import importlib.util

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.evals.agents.g1_tracker import State, TrackerSubject, read_state
from dimos.evals.environments.g1_tracking import TrackingEnvironment


def test_root_velocity_is_at_pelvis_origin_and_gyro_uses_link_axes():
    model = mujoco.MjModel.from_xml_string("""
    <mujoco><worldbody><body name="pelvis">
      <freejoint/>
      <inertial pos="0.1 0.02 -0.07" quat="0.70710678 0.70710678 0 0"
                mass="5" diaginertia="0.2 0.3 0.4"/>
      <geom type="box" size="0.1 0.1 0.1"/>
    </body></worldbody></mujoco>""")
    data = mujoco.MjData(model)
    data.qpos[:3] = [2, 3, 0.8]
    data.qpos[3:7] = Rotation.from_euler("zyx", [0.4, -0.2, 0.3]).as_quat(scalar_first=True)
    data.qvel[:] = [0.2, -0.3, 0.4, 1, 2, 3]
    empty = np.array([], dtype=np.int32)

    state = read_state(model, data, empty, empty, model.body("pelvis").id)

    np.testing.assert_allclose(state.velocity, [0.2, -0.3, 0.4], atol=1e-14)
    np.testing.assert_allclose(state.gyro, [1, 2, 3], atol=1e-14)
    np.testing.assert_allclose(state.position, [2, 3, 0.8], atol=1e-14)
    np.testing.assert_allclose(state.quat, data.qpos[3:7], atol=1e-14)


def test_coordinator_odometry_uses_child_frame_twist_not_native_world_velocity():
    state = State(
        q=np.zeros(29),
        dq=np.zeros(29),
        quat=Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True),
        gyro=np.array([1.0, 2.0, 3.0]),
        position=np.array([2.0, 3.0, 0.8]),
        velocity=np.array([-0.2, 0.3, 0.4]),
    )

    message = state.odometry(ts=12.0, frame_id="episode", child_frame_id="pelvis")

    np.testing.assert_allclose(tuple(message.linear_velocity), [0.3, 0.2, 0.4], atol=1e-14)
    np.testing.assert_allclose(tuple(message.angular_velocity), [1, 2, 3])
    np.testing.assert_allclose(tuple(message.position), [2, 3, 0.8])
    np.testing.assert_allclose(
        Rotation.from_quat(tuple(message.orientation)).apply(tuple(message.linear_velocity)),
        state.velocity,
        atol=1e-14,
    )
    assert (message.ts, message.frame_id, message.child_frame_id) == (12.0, "episode", "pelvis")


@pytest.mark.parametrize("policy", ["sonic", "humanoid_gpt", "holosoma_local"])
def test_sparse_comparison_rejects_unsupported_policy_before_environment_start(policy):
    environment = TrackingEnvironment()
    try:
        with pytest.raises(ValueError, match="require a Holosoma Global subject"):
            TrackerSubject(policy=policy, reference_mode="three_point").preflight(environment)
    finally:
        environment.stop()
