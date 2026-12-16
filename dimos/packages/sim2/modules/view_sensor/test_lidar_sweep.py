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

"""The Rust sweep against SimLidar's numpy one, both casting into the same scene from the same seed."""

from dataclasses import replace

import mujoco
import numpy as np
import pytest

from dimos.packages.sim2.modules.view_sensor.lidar_sweep import LidarSweep
from dimos.packages.sim2.modules.view_sensor.ray_scene import RayScene
from dimos.simulation.sensors.airy.lidar import LENS_HEIGHT, RETURNS as AIRY_RETURNS
from dimos.simulation.sensors.airy.pattern import AiryPattern
from dimos.simulation.sensors.lidar import SimLidar
from dimos.simulation.sensors.mid360.pattern import Mid360Pattern
from dimos.simulation.sensors.mujoco_raycaster import MujocoRaycaster

_TETRA = "0 0 0  0.4 0 0  0 0.4 0  0 0 0.4"
_ROOM = f"""
    <mujoco><asset><mesh name="tetra" vertex="{_TETRA}"/></asset><worldbody>
      <geom type="plane" size="0 0 1"/><geom type="box" size="6 0.1 2" pos="0 5 2"/>
      <geom type="box" size="0.1 6 2" pos="-5 0 2"/><geom type="box" size="0.5 0.5 1" pos="3 0 1" euler="0 0 30"/>
      <geom type="mesh" mesh="tetra" pos="-2 1 0.5"/><geom type="cylinder" size="0.2 1" pos="0 -3 1"/>
      <geom type="ellipsoid" size="0.3 0.5 0.2" pos="2 -2 2"/>
      <body name="walker" pos="1 2 1">
        <freejoint/><geom type="mesh" mesh="tetra"/><geom type="sphere" size="0.2" pos="0 0 0.6"/>
        <body name="arm" pos="0.5 0 0">
          <joint type="hinge" axis="0 0 1"/><geom type="capsule" size="0.05 0.3" euler="0 90 0"/>
          <geom type="box" size="0.1 0.1 0.1" pos="0.4 0 0"/>
        </body>
      </body>
    </worldbody></mujoco>"""
# Every ray that hits returns, at its exact range: what is left to differ is where each ray goes and lands.
_NOISELESS = replace(
    AIRY_RETURNS,
    noise_floor_m=0.0,
    noise_per_m=0.0,
    incidence_p_return=(1.0,) * len(AIRY_RETURNS.incidence_deg),
)
_ORIGIN = np.array([0.3, -0.2, 1.1])
_TILTED = np.asarray(
    [[np.cos(0.3), -np.sin(0.3), 0.0], [np.sin(0.3), np.cos(0.3), 0.0], [0.0, 0.0, 1.0]]
) @ np.asarray([[1.0, 0.0, 0.0], [0.0, np.cos(0.2), -np.sin(0.2)], [0.0, np.sin(0.2), np.cos(0.2)]])


def _room() -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_string(_ROOM)
    data = mujoco.MjData(model)
    data.qpos[:8] = [1.5, 1.0, 1.2, np.cos(0.4), 0.0, np.sin(0.4), 0.0, 1.0]
    mujoco.mj_kinematics(model, data)
    return model, data


def _rosette() -> Mid360Pattern:
    """A Mid360Pattern of made-up coefficients: a ring tilted up, wobbling, four channels apart."""
    coefs = np.random.default_rng(5).normal(scale=0.05, size=(4, 15, 3))
    coefs[:, 0] += [0.2, 0.0, 0.3]
    coefs[:, 5:7] += [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]
    return Mid360Pattern(181.0, 9.9, 2, 1, coefs)


@pytest.mark.parametrize("pattern", [AiryPattern(), _rosette()], ids=["airy", "mid360"])
def test_with_no_noise_the_rust_sweep_lands_where_simlidar_lands(pattern: object) -> None:
    model, data = _room()
    scene = RayScene(model, data, (0,))
    numpy_lidar = SimLidar(scene, pattern, 7, _NOISELESS, lens_height=LENS_HEIGHT)  # type: ignore[arg-type]
    rust = LidarSweep(SimLidar(scene, pattern, 7, _NOISELESS, lens_height=LENS_HEIGHT))  # type: ignore[arg-type]
    for keep_every in (1, 3, 1):
        ours = rust.cast(_ORIGIN, _TILTED, 17_280, keep_every)
        theirs = numpy_lidar.cast(_ORIGIN, _TILTED, 17_280, keep_every)
        assert ours.shape == theirs.shape and len(ours) > 500
        np.testing.assert_allclose(ours, theirs, rtol=0, atol=1e-6)


def test_the_rust_scene_casts_what_mujoco_casts() -> None:
    model, data = _room()
    directions = AiryPattern().directions(0, 86_400) @ _TILTED.T
    ours, our_normals = RayScene(model, data, (0,)).cast(_ORIGIN, directions, 30.0)
    everything = np.ones(6, dtype=np.uint8)
    theirs, their_normals = MujocoRaycaster(model, data, everything).cast(_ORIGIN, directions, 30.0)
    # mj_multiRay's cutoff skips geoms beyond it, but an endless plane is never beyond it.
    theirs[theirs > 30.0] = -1.0
    # The BVH casts in float32 and MuJoCo in float64, so a ray grazing an edge may land on either face.
    agree = (ours > 0) == (theirs > 0)
    agree[ours > 0] &= np.isclose(ours[ours > 0], theirs[ours > 0], atol=1e-4)
    assert np.count_nonzero(~agree) <= len(directions) // 1000
    both = agree & (ours > 0)
    cosines = np.abs(np.sum(our_normals[both] * their_normals[both], axis=1))
    assert cosines == pytest.approx(1.0, abs=1e-4)


def test_with_noise_the_rust_sweep_keeps_and_spreads_as_simlidar_does() -> None:
    model, data = _room()
    scene = RayScene(model, data, (0,))
    pattern = AiryPattern()
    returns = replace(AIRY_RETURNS, noise_floor_m=0.03)
    numpy_lidar = SimLidar(scene, pattern, 11, returns, lens_height=LENS_HEIGHT)
    rust = LidarSweep(SimLidar(scene, pattern, 11, returns, lens_height=LENS_HEIGHT))
    ours = np.concatenate([rust.cast(_ORIGIN, _TILTED, 17_280) for _ in range(5)])
    theirs = np.concatenate([numpy_lidar.cast(_ORIGIN, _TILTED, 17_280) for _ in range(5)])
    assert len(ours) == pytest.approx(len(theirs), rel=0.01)
    assert not np.array_equal(ours[:100], theirs[:100])

    def range_errors(points: np.ndarray) -> np.ndarray:
        # Each return's range against a noiseless cast along its own ray.
        lens = np.array([0.0, 0.0, LENS_HEIGHT])
        along = points.astype(np.float64) - lens
        ranges = np.linalg.norm(along, axis=1)
        exact, _ = scene.cast(_ORIGIN + _TILTED @ lens, (along / ranges[:, None]) @ _TILTED.T, 30.0)
        errors = ranges - exact
        return errors[(exact > 0) & (np.abs(errors) < 0.5)]

    errors_ours, errors_theirs = range_errors(ours), range_errors(theirs)
    assert len(errors_ours) > 0.95 * len(ours)
    assert abs(np.mean(errors_ours)) < 0.002
    assert np.std(errors_ours) == pytest.approx(np.std(errors_theirs), rel=0.05)
