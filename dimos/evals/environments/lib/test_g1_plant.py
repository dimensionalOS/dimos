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

"""Whole translation paths and attached geometry determine arm clearance."""

import importlib.util

import numpy as np
import pytest

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.evals.environments.lib.g1_plant import sweep_drift_bound, swept_arm_clearance


@pytest.fixture
def sweep_scene(request: pytest.FixtureRequest) -> mujoco.MjModel:
    xml = """
    <mujoco><worldbody>
      <body name="main/pelvis" pos="0 0 .5"><freejoint/>
        <geom size=".01" mass="1" contype="0" conaffinity="0"/>
        <body name="main/left_wrist_yaw_link">
          <geom name="hand" size=".05"/>
          <body name="mounted_camera_without_robot_prefix" pos="0 0 .12">
            <geom name="camera" size=".01"/>
          </body>
        </body>
      </body>
      <body name="main/obstacle" pos=".5 0 .5"><geom name="obstacle" size=".05"/></body>
    </worldbody></mujoco>
    """
    condition = getattr(request, "param", "default")
    if condition == "exclude":
        xml = xml.replace(
            "</mujoco>",
            '<contact><exclude body1="main/left_wrist_yaw_link" body2="main/obstacle"/></contact></mujoco>',
        )
    elif condition == "explicit":
        xml = xml.replace(
            '<geom name="hand" size=".05"/>',
            '<geom name="hand" size=".05" contype="0" conaffinity="0"/>',
        )
        xml = xml.replace(
            "</mujoco>", '<contact><pair geom1="hand" geom2="obstacle"/></contact></mujoco>'
        )
    elif condition == "moving":
        xml = xml.replace('<geom name="obstacle"', '<freejoint/><geom name="obstacle"')
    return mujoco.MjModel.from_xml_string(xml)


def test_sweep_rejects_collision_between_clear_endpoints(sweep_scene: mujoco.MjModel) -> None:
    q = mujoco.MjData(sweep_scene).qpos.copy()
    original = q.copy()

    result = swept_arm_clearance(sweep_scene, q, np.array([1.0, 0, 0]), clearance=0.04, spacing=1.0)

    # Even coarse sampling cannot claim success from the two clear endpoints.
    assert [row["clearance_m"] for row in result["rows"]] == pytest.approx([0.4, 0.4])
    assert result["conservative_continuous_clearance_m"] == pytest.approx(-0.1)
    assert result["passed"] is False
    np.testing.assert_array_equal(q, original)


def test_sweep_includes_external_obstacle_even_when_it_has_robot_name_prefix(
    sweep_scene: mujoco.MjModel,
) -> None:
    result = swept_arm_clearance(
        sweep_scene,
        mujoco.MjData(sweep_scene).qpos.copy(),
        np.array([1.0, 0, 0]),
        clearance=0.04,
        spacing=0.1,
    )

    assert result["minimum"]["clearance_m"] == pytest.approx(-0.1)
    assert result["minimum"]["pair"] == ["main/left_wrist_yaw_link", "main/obstacle"]
    assert result["passed"] is False


def test_attached_camera_moves_with_robot_and_is_not_an_environment_obstacle(
    sweep_scene: mujoco.MjModel,
) -> None:
    result = swept_arm_clearance(
        sweep_scene,
        mujoco.MjData(sweep_scene).qpos.copy(),
        np.array([0, 1.0, 0]),
        clearance=0.08,
        spacing=0.01,
    )

    # Hand-to-camera separation is .06 m, below this requested environmental
    # clearance. It is not a collision along the external approach path.
    assert result["passed"] is True
    assert result["conservative_continuous_clearance_m"] >= 0.095 - 1e-12


def test_camera_geometry_is_screened_against_the_environment(sweep_scene: mujoco.MjModel) -> None:
    sweep_scene.body_pos[sweep_scene.body("main/obstacle").id, 2] = 0.62

    result = swept_arm_clearance(
        sweep_scene,
        mujoco.MjData(sweep_scene).qpos.copy(),
        np.array([1.0, 0, 0]),
        clearance=0.04,
        spacing=0.1,
    )

    assert result["minimum"]["pair"] == ["mounted_camera_without_robot_prefix", "main/obstacle"]
    assert result["minimum"]["clearance_m"] == pytest.approx(-0.06)
    assert result["passed"] is False


@pytest.mark.parametrize("sweep_scene", ["exclude"], indirect=True)
def test_sweep_respects_plant_body_exclusions(sweep_scene: mujoco.MjModel) -> None:
    data = mujoco.MjData(sweep_scene)
    result = swept_arm_clearance(
        sweep_scene, data.qpos.copy(), np.array([1.0, 0, 0]), clearance=0.04
    )

    data.qpos[0] = 0.5
    mujoco.mj_forward(sweep_scene, data)
    assert data.ncon == 0
    assert result["passed"] is True
    assert result["minimum"]["pair"] == ["mounted_camera_without_robot_prefix", "main/obstacle"]


@pytest.mark.parametrize("sweep_scene", ["explicit"], indirect=True)
def test_explicit_contact_pair_is_checked_despite_disabled_geom_masks(
    sweep_scene: mujoco.MjModel,
) -> None:
    data = mujoco.MjData(sweep_scene)
    result = swept_arm_clearance(
        sweep_scene, data.qpos.copy(), np.array([1.0, 0, 0]), clearance=0.04
    )

    data.qpos[0] = 0.5
    mujoco.mj_forward(sweep_scene, data)
    assert data.ncon == 1
    assert result["passed"] is False
    assert result["minimum"]["pair"] == ["main/left_wrist_yaw_link", "main/obstacle"]


def test_sweep_result_is_reduced_by_robot_motion_and_changed_translation(
    sweep_scene: mujoco.MjModel,
) -> None:
    before = mujoco.MjData(sweep_scene).qpos.copy()
    after = before.copy()
    after[0] += 0.02

    bound = sweep_drift_bound(
        sweep_scene, before, after, np.array([1.0, 0, 0]), np.array([1.01, 0, 0])
    )

    assert bound == pytest.approx(0.03)


@pytest.mark.parametrize("sweep_scene", ["moving"], indirect=True)
def test_obstacle_motion_invalidates_a_previously_clear_sweep(sweep_scene: mujoco.MjModel) -> None:
    before = mujoco.MjData(sweep_scene).qpos.copy()
    obstacle = sweep_scene.body("main/obstacle").id
    address = sweep_scene.jnt_qposadr[sweep_scene.body_jntadr[obstacle]]
    before[address] = 0.15
    after = before.copy()
    after[address] -= 0.02
    shift = np.array([0, 0.1, 0])
    previous = swept_arm_clearance(sweep_scene, before, shift, clearance=0.04)

    drift = sweep_drift_bound(sweep_scene, before, after, shift, shift)
    current = swept_arm_clearance(sweep_scene, after, shift, clearance=0.04)

    assert previous["passed"] is True
    assert drift == pytest.approx(0.02)
    assert previous["conservative_continuous_clearance_m"] - drift < 0.04
    assert current["passed"] is False


def test_sweep_drift_accounts_for_rotation_of_attached_geometry(
    sweep_scene: mujoco.MjModel,
) -> None:
    before = mujoco.MjData(sweep_scene).qpos.copy()
    after = before.copy()
    after[3:7] = [np.cos(0.1), 0, np.sin(0.1), 0]
    shift = np.array([1.0, 0, 0])

    bound = sweep_drift_bound(sweep_scene, before, after, shift, shift)

    # Camera centre orbits 12 cm from the root; its 1 cm radius also rotates.
    assert bound == pytest.approx(2 * (0.12 + 0.01) * np.sin(0.1), abs=1e-12)


@pytest.mark.parametrize("clearance,spacing", [(0.0, 0.01), (0.01, 0.0), (float("nan"), 0.01)])
def test_invalid_sweep_distances_cannot_produce_a_pass(
    sweep_scene: mujoco.MjModel, clearance: float, spacing: float
) -> None:
    with pytest.raises(ValueError, match="positive distances"):
        swept_arm_clearance(
            sweep_scene,
            mujoco.MjData(sweep_scene).qpos.copy(),
            np.zeros(3),
            clearance=clearance,
            spacing=spacing,
        )
