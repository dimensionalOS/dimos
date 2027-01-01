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

"""Physical values shared by offline replay and Sim2's compiled plant."""

from __future__ import annotations

import mujoco

from dimos.sysid.calibration import Value


def _mounted_collider(model: mujoco.MjModel, mount: str, target: str) -> str:
    # Sim2 shortens body names to owner/link. Colliders retain absolute USD
    # paths, including the scene prim under which the device was mounted.
    suffix = "/" + target.lstrip("/")
    matches = [
        model.geom(i).name
        for i in range(model.ngeom)
        if model.geom(i).name.endswith(suffix)
        and model.body(model.geom_bodyid[i]).name.startswith(mount + "/")
    ]
    if len(matches) != 1:
        raise ValueError(f"Expected one collider {target} on {mount}, found {matches}")
    return str(matches[0])


def apply_values(
    model: mujoco.MjModel, data: mujoco.MjData, values: tuple[Value, ...], mount: str = ""
) -> tuple[Value, ...]:
    """Bind local names and return the effective values read back from the plant.

    A mass change scales inertia at fixed shape and mass distribution. A pair
    coefficient affects only the two sliding directions of an explicit pair.
    """
    applied = []
    for entry in values:
        name = f"{mount}/{entry.target}" if mount else entry.target
        if entry.property == "mass":
            body = model.body(name)
            if entry.value <= 0 or body.mass[0] <= 0:
                raise ValueError(f"Expected positive mass for {name}")
            body.inertia[:] *= entry.value / body.mass[0]
            body.mass[0] = entry.value
            value = body.mass[0]
        elif entry.property == "sliding_friction":
            if mount:
                name = _mounted_collider(model, mount, entry.target)
            geom = model.geom(name)
            geom.friction[0] = entry.value
            value = geom.friction[0]
        elif entry.property == "pair_friction":
            pair = model.pair(name)
            if pair.dim[0] < 3:
                raise ValueError(f"Contact pair {name} has no sliding directions")
            pair.friction[:2] = entry.value
            value = pair.friction[0]
        else:
            joint = model.joint(name)
            if joint.type[0] not in (
                int(mujoco.mjtJoint.mjJNT_HINGE),
                int(mujoco.mjtJoint.mjJNT_SLIDE),
            ):
                raise ValueError(f"Expected a scalar joint: {name}")
            field = getattr(model, f"dof_{entry.property}")
            field[joint.dofadr[0]] = entry.value
            value = field[joint.dofadr[0]]
        applied.append(Value(target=name, property=entry.property, value=value))
    if values:
        mujoco.mj_setConst(model, data)  # type: ignore[attr-defined]
    return tuple(applied)
