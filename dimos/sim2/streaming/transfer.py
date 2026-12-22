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

"""Transactional transfer at a MuJoCo integration boundary."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np

from dimos.sim2.streaming.geometry import PREFIX, Vertices, Window

_STATE = mj.mjtState.mjSTATE_INTEGRATION


@dataclass(frozen=True)
class Handoff:
    data: mj.MjData
    contacts: int
    max_acceleration_change: float


def _identity(model: mj.MjModel, index: int) -> str:
    name = model.geom(index).name
    if name:
        return str(name)
    body = int(model.geom_bodyid[index])
    return f"#{body}/{index - int(model.body_geomadr[body])}"


def _contacts(model: mj.MjModel, data: mj.MjData) -> list[tuple[str, str]]:
    return sorted(
        (_identity(model, int(a)), _identity(model, int(b)))
        for a, b in data.contact.geom
        if a >= 0 and b >= 0
    )


def _state(model: mj.MjModel, data: mj.MjData) -> Vertices:
    buf = np.empty(mj.mj_stateSize(model, _STATE), dtype=np.float64)
    mj.mj_getState(model, data, buf, _STATE)
    return buf


def transfer(
    old: mj.MjModel, live: mj.MjData, previous: Window | None, candidate: Window
) -> Handoff | None:
    """Reject changed support without mutating the live data, even on failure."""
    new = candidate.model
    if (
        (old.nbody, old.njnt, old.nu, old.nq, old.nv, old.na)
        != (new.nbody, new.njnt, new.nu, new.nq, new.nv, new.na)
        or any(old.joint(i).name != new.joint(i).name for i in range(old.njnt))
        or any(old.body(i).name != new.body(i).name for i in range(old.nbody))
        or any(old.actuator(i).name != new.actuator(i).name for i in range(old.nu))
        or not np.array_equal(old.jnt_type, new.jnt_type)
        or not np.array_equal(old.jnt_qposadr, new.jnt_qposadr)
        or not np.array_equal(old.jnt_dofadr, new.jnt_dofadr)
        or not np.array_equal(old.actuator_trnid, new.actuator_trnid)
        or mj.mj_stateSize(old, _STATE) != mj.mj_stateSize(new, _STATE)
    ):
        raise ValueError("A static window changed the native control or state layout")
    # Sim2 updates these gains at runtime. They are model fields, so a
    # mjSTATE_INTEGRATION snapshot alone silently loses active servo targets.
    new.actuator_gainprm[:] = old.actuator_gainprm
    new.actuator_biasprm[:] = old.actuator_biasprm
    new.opt.timestep = old.opt.timestep
    new.opt.gravity[:] = old.opt.gravity
    state = _state(old, live)
    result = mj.MjData(new)
    mj.mj_setState(new, result, state, _STATE)
    mj.mj_forward(new, result)
    change = 0.0
    if previous is not None:
        # mj_step may leave contacts corresponding to the previous tick.
        # Check both that support and the pose about to be integrated.
        probe = mj.MjData(old)
        mj.mj_setState(old, probe, state, _STATE)
        mj.mj_forward(old, probe)
        current = _contacts(old, probe)
        if current != _contacts(new, result):
            return None
        for pair in _contacts(old, live) + current:
            for name in pair:
                if name.startswith(PREFIX):
                    key = name[len(PREFIX) :]
                    if key not in candidate.pieces or not np.array_equal(
                        previous.pieces[key], candidate.pieces[key]
                    ):
                        return None
        change = float(np.max(np.abs(probe.qacc - result.qacc), initial=0))
    # Forward dynamics may update solver history. Restore every integration
    # field after refreshing derived observations and check before adopting.
    mj.mj_setState(new, result, state, _STATE)
    if not np.array_equal(_state(new, result), state):
        raise RuntimeError("Integration state changed during window transfer")
    return Handoff(result, int(result.ncon), change)
