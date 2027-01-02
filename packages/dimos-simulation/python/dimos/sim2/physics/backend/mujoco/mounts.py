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


"""Resolve mounted free bases, initial servo targets and contact selectors once at load."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from fnmatch import fnmatchcase
import math
from typing import Any

import mujoco
import numpy as np

from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.sim2.contacts import CONTACT_STATE
from dimos.sim2.physics.backend.mujoco.drives import usd_drives
from dimos.sim2.physics.backend.mujoco.names import resolve, resolved, short_names
from dimos.sim2.projection import LAYOUT, property_row
from dimos.sim2.state import WORLD, entity_id
from dimos.sim2.utils.devices import SimulatedRobot
from dimos.utils.usd_utils.pxr import frame_name

_SINGLE_DOF = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


class Mounts:
    """Metadata for one compiled model. The live MjData stays on the physics owner."""

    def __init__(
        self,
        model: mujoco.MjModel,
        simulated: Sequence[SimulatedRobot],
        object_contact_rates: Mapping[str, float],
        joint_ids: tuple[str, ...],
        body_ids: tuple[str, ...],
    ) -> None:
        self.model = model
        self._body_ids = body_ids
        self._robots = {robot.robot_id: robot for robot in simulated}
        self._roots = self._entity_roots()
        self._contacts: dict[str, CborObservation] = {}
        self._joint_owners: dict[str, str] = {}
        self.held: set[str] = set()
        layout = []
        for name, body in self._roots.items():
            robot = self._robots.get(name)
            indices, _ = self._joints_of(name, body)
            joints = [joint_ids.index(model.joint(index).name) for index in indices]
            layout.append(
                [name, body - 1, joints, robot is not None, robot.odom_frame if robot else None]
            )
        for joint in joint_ids:
            owners = [robot for robot in self._robots if joint.startswith(robot + "/")]
            if owners:
                self._joint_owners[joint] = max(owners, key=len)
        self.layout = property_row(WORLD, LAYOUT, layout)
        self.initial = {}
        for robot in simulated:
            for joint, (_, _, target) in usd_drives(
                robot.model.usd, robot.model.asset_root, key=frame_name
            ).items():
                found = resolved(list(joint_ids), f"{robot.robot_id}/{joint}")
                if found is not None:
                    self.initial[found] = target
        self._contact_rates = {
            r.robot_id: r.contact_rate_hz for r in simulated if r.contact_rate_hz > 0
        }
        # Resolve scene groups once. A change of layout may change the
        # population. A typo or an ambiguous rate must still fail at startup.
        objects = self._roots.keys() - self._robots.keys()
        for pattern, rate in (object_contact_rates or {}).items():
            names = sorted(name for name in objects if fnmatchcase(name, pattern))
            if not names:
                raise ValueError(
                    f"Expected a movable scene object for contact observations: {pattern!r}"
                )
            if not math.isfinite(rate) or not 0 < rate <= 1 / self.model.opt.timestep:
                raise ValueError(f"Invalid contact sampling rate for {pattern!r}: {rate}")
            for name in names:
                if name in self._contact_rates:
                    raise ValueError(f"Overlapping contact rate selectors for {name!r}")
                self._contact_rates[name] = rate
        self._contact_next = dict.fromkeys(self._contact_rates, 0.0)
        self._body_names = (
            [self.model.body(i).name for i in range(self.model.nbody)] if self._contact_next else []
        )
        # Ownership is compiled once, not rediscovered for every contact/tick.
        self._contact_owner = (
            {
                body: frozenset(
                    robot_id
                    for robot_id in self._contact_next
                    if self._descends(body, self._roots[robot_id])
                )
                for body in range(self.model.nbody)
            }
            if self._contact_next
            else {}
        )

        self.rebind(model)
        self.reset()

    def rebind(self, model: mujoco.MjModel) -> None:
        """Refresh geometry indices after a static-only recompile, preserving device clocks."""
        scratch = mujoco.MjData(model) if self._contact_next else None
        # Select requested contacts in bulk. A kitchen can contain hundreds
        # of solver contacts unrelated to the requested hands and props.
        selector = np.array(
            [bool(self._contact_owner.get(int(body))) for body in model.geom_bodyid],
            dtype=bool,
        )
        # Complete both allocations before replacing any native handle.
        self.model = model
        self._contact_data = scratch
        self._watched_geom = selector

    def invalidate_contacts(self) -> None:
        """Resample after an explicit pose edit without resetting command or hold state."""
        for name in self._contact_next:
            self._contact_next[name] = 0.0
        self._contacts.clear()

    def reset(self) -> None:
        self.held = {
            robot.robot_id for robot in self._robots.values() if robot.held_until_commanded
        }
        self.invalidate_contacts()

    def commanded(self, names: list[str]) -> None:
        for name in names:
            if name in self._joint_owners:
                self.held.discard(self._joint_owners[name])

    def observations(self, data: mujoco.MjData, stamp_ns: int) -> list[CborObservation]:
        due = {name for name, when in self._contact_next.items() if data.time + 1e-9 >= when}
        if due:
            # Refresh derived contacts on a scratch copy. Never disturb solver warm starts.
            assert self._contact_data is not None
            mujoco.mj_copyData(self._contact_data, self.model, data)
            mujoco.mj_forward(self.model, self._contact_data)
            self._publish_contacts(due, stamp_ns / 1e9)
        return [self.layout, *self._contacts.values()]

    def _entity_roots(self) -> dict[str, int]:
        model = self.model
        bodies = [model.body(body).name for body in range(model.nbody)]
        # A root link is its prim path (toy/Geometry/base); the world names it under its robot (dog/base).
        roots = {
            robot_id: model.body(resolve(bodies, f"{robot_id}/{r.model.root_link}")).id
            for robot_id, r in self._robots.items()
        }
        robot_roots = set(roots.values())
        # The mount body a robot hangs off (freed, so jointed) is the robot's, not an object that would shorten to the robot's own name.
        holders = {int(model.body_rootid[body]) for body in robot_roots}
        jointed = set(model.body_rootid[model.jnt_bodyid])
        objects = [
            body
            for body in range(1, model.nbody)
            if model.body_parentid[body] == 0
            and body not in robot_roots
            and body not in holders
            and body in jointed
        ]
        names = [model.body(body).name or f"body{body}" for body in objects]
        short = short_names(names)
        for body, name in zip(objects, names, strict=True):
            # And never let an object take a robot's name, whatever it is called.
            if short[name] not in roots:
                roots[short[name]] = body
        return roots

    def _publish_contacts(self, due: set[str], stamp: float) -> None:
        """Only requested entity contacts, over the existing typed world frame."""
        model, data = self.model, self._contact_data
        assert data is not None
        found: dict[str, list[dict[str, Any]]] = {name: [] for name in due}
        force = np.zeros(6)
        contacts = data.contact
        valid = (contacts.efc_address >= 0) & (contacts.geom >= 0).all(axis=1)
        active = np.flatnonzero(valid)
        watched = self._watched_geom[contacts.geom[active]].any(axis=1)
        for index in active[watched].tolist():
            contact = contacts[index]
            a, b = (int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2))
            owners = {
                owner for body in (a, b) for owner in self._contact_owner[body] if owner in due
            }
            if not owners:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            sample = {
                "body_a": self._body_names[a],
                "body_b": self._body_names[b],
                "point": contact.pos.tolist(),
                "normal_on_b": contact.frame[:3].tolist(),
                "normal_force_n": max(0.0, float(force[0])),
            }
            for owner in owners:
                found[owner].append(sample)
        for name in due:
            body = self._roots[name]
            twist = np.empty(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, twist, 0)
            velocity = twist[[3, 4, 5, 0, 1, 2]]
            self._contacts[name] = property_row(
                entity_id(self._body_ids[body - 1]),
                CONTACT_STATE,
                {
                    "ts": stamp,
                    "entity": name,
                    "backend": "mujoco",
                    "pose": [*data.xpos[body].tolist(), *data.xquat[body, [1, 2, 3, 0]].tolist()],
                    "velocity": velocity.tolist(),
                    "contacts": found[name],
                },
            )
            self._contact_next[name] = float(data.time) + 1 / self._contact_rates[name]

    def _joints_of(self, name: str, body: int) -> tuple[list[int], list[str]]:
        """The single-dof joints in this body's subtree, not its kinematic tree, whose root is the scene frame the robot hangs off."""
        model = self.model
        joints = [
            j
            for j in range(model.njnt)
            if self._descends(int(model.jnt_bodyid[j]), body)
            and int(model.jnt_type[j]) in _SINGLE_DOF
        ]
        prefix = f"{name}/" if name in self._robots else ""
        return joints, [model.joint(j).name.removeprefix(prefix) for j in joints]

    def _descends(self, body: int, ancestor: int) -> bool:
        parents = self.model.body_parentid
        while body > 0:
            if body == ancestor:
                return True
            body = int(parents[body])
        return body == ancestor
