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

"""Identify a tote/table interaction from three synthetic slides and reverse direction."""

from hashlib import sha256

import mujoco
import numpy as np

from dimos.sim2.state import model_revision
from dimos.sysid.identification import Parameter, identify, score
from dimos.sysid.mujoco import Motion, Translation

CONTACT = """
<mujoco>
  <worldbody>
    <geom name="table" type="plane" size="1 1 .1"/>
    <body name="tote" pos="0 0 .1"><freejoint/>
      <geom name="base" type="box" size=".1 .1 .1"/>
    </body>
  </worldbody>
  <contact><pair name="tote_table" geom1="base" geom2="table" friction="{mu} {mu}"/></contact>
</mujoco>
"""


def slide(speed: float) -> Motion:
    """Observe a reference plant and give the estimator only the nominal one and its data."""
    reference = mujoco.MjModel.from_xml_string(CONTACT.format(mu=0.27))
    state = mujoco.MjData(reference)
    state.qvel[0] = speed
    ticks = np.arange(1, 401)
    positions = np.empty(len(ticks))
    for i in range(len(ticks)):
        mujoco.mj_step(reference, state)
        positions[i] = state.qpos[0]

    xml = CONTACT.format(mu=0.5)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qvel[0] = speed
    return Motion(
        model,
        data,
        np.empty((len(ticks), 0)),
        {Translation("tote", "x"): (ticks * model.opt.timestep, positions)},
        model_revision=model_revision(xml),
        capture_sha256=sha256(positions.tobytes()).hexdigest(),
    )


def main() -> None:
    train = [slide(speed) for speed in (1.0, 1.5, 2.0)]
    held_out = [slide(-1.6)]
    parameter = Parameter(("tote_table",), "pair_friction", 0.5, 0.1, 0.8)
    fit = identify(train, [parameter], unit="tote on desk")
    print(f"Sliding friction (truth 0.27): {fit.calibration.values[0].value:.6f}")
    print(f"Nominal reverse slide RMSE: {score(held_out)['tote.x'] * 1000:.3f} mm")
    print(f"Fitted reverse slide RMSE: {score(held_out, fit.calibration)['tote.x'] * 1000:.3f} mm")


if __name__ == "__main__":
    main()
