# Copyright 2027 Dimensional Inc.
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

"""Known dynamics from an analytic force experiment and an independently stepped contact."""

from hashlib import sha256
from pathlib import Path

import mujoco
import numpy as np
import pytest

from dimos.sim2.physics.backend.mujoco.calibration import apply_values
from dimos.sim2.state import model_revision
from dimos.sysid.calibration import Calibration
from dimos.sysid.examples.slide import CONTACT, slide
from dimos.sysid.identification import Parameter, identify, score
from dimos.sysid.mujoco import Motion

_SLIDE = """
<mujoco>
  <worldbody>
    <body name="payload"><joint name="x" type="slide" axis="1 0 0"/>
      <geom type="box" size=".1 .1 .1" mass="1"/>
    </body>
  </worldbody>
  <actuator><motor joint="x"/></actuator>
</mujoco>
"""


def _push(force: float) -> Motion:
    """Semi-implicit Euler under constant force on an independently known 2.5 kg load."""
    model = mujoco.MjModel.from_xml_string(_SLIDE)
    ticks = np.arange(1, 251)
    dt = model.opt.timestep
    q = force / 2.5 * dt**2 * ticks * (ticks + 1) / 2
    return Motion(
        model,
        mujoco.MjData(model),
        np.full((len(q), 1), force),
        {"x": (ticks * dt, q)},
        model_revision=model_revision(_SLIDE),
        capture_sha256=sha256(q.tobytes()).hexdigest(),
    )


def test_known_force_identifies_mass_and_predicts_reverse_motion(tmp_path: Path) -> None:
    train, test = _push(3.0), _push(-5.0)
    fit = identify([train], [Parameter(("payload",), "mass", 1, 0.1, 5)], unit="crate")
    assert fit.calibration.values[0].value == pytest.approx(2.5)
    assert fit.rank == 1
    assert fit.active_bounds == (0,)
    path = tmp_path / "crate.json"
    fit.calibration.save(path)
    profile = Calibration.load(path)
    assert profile.revision == fit.calibration.revision
    assert score([test], profile)["x"] < 1e-8
    assert score([test])["x"] > 0.1
    with pytest.raises(ValueError, match="fit capture"):
        score([train], profile)
    model = mujoco.MjModel.from_xml_string(_SLIDE)
    before = model.body("payload").inertia.copy()
    apply_values(model, mujoco.MjData(model), profile.values)
    np.testing.assert_allclose(model.body("payload").inertia, 2.5 * before)


def test_resting_load_gives_no_mass_information() -> None:
    fit = identify([_push(0.0)], [Parameter(("payload",), "mass", 1, 0.1, 5)], unit="crate")
    assert fit.rank == 0
    assert fit.sensitivity == (0,)


def test_sliding_friction_is_local_to_the_measured_pair() -> None:
    train = [slide(speed) for speed in (1.0, 1.5, 2.0)]
    test = slide(-1.6)
    parameter = Parameter(("tote_table",), "pair_friction", 0.5, 0.1, 0.8)
    profile = identify(train, [parameter], unit="tote on desk").calibration
    assert profile.values[0].value == pytest.approx(0.27, abs=1e-3)
    assert score([test], profile)["tote.x"] < 1e-3
    assert score([test])["tote.x"] > 0.01
    model = mujoco.MjModel.from_xml_string(CONTACT.format(mu=0.5))
    before = model.geom_friction.copy()
    apply_values(model, mujoco.MjData(model), profile.values)
    np.testing.assert_allclose(model.pair("tote_table").friction[:2], profile.values[0].value)
    np.testing.assert_array_equal(model.geom_friction, before)


def test_feedback_controller_predicts_from_the_simulated_state_each_time() -> None:
    def track(model, data, targets):
        trajectory = np.empty((len(targets), 1))
        for i, target in enumerate(targets):
            data.ctrl[:] = target - data.qpos
            mujoco.mj_step(model, data)
            trajectory[i] = data.qpos
        return trajectory

    model = mujoco.MjModel.from_xml_string(_SLIDE)
    data = mujoco.MjData(model)
    data.qpos[0] = 0.5
    targets = np.ones((2, 1))
    dt = model.opt.timestep
    # Unit mass. Recompute the position error after the first step.
    q = np.array([0.5 + 0.5 * dt**2, 0.5 + 1.5 * dt**2 - 0.5 * dt**4])
    motion = Motion(
        model,
        data,
        targets,
        {"x": (np.array([dt, 2 * dt]), q)},
        model_revision=model_revision(_SLIDE),
        capture_sha256=sha256(q.tobytes()).hexdigest(),
        simulate=track,
    )
    data.qpos[0] = 1.0
    first = score([motion])
    assert first["x"] < 1e-14
    assert score([motion]) == first
