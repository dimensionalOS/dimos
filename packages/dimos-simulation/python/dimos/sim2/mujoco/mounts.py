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


"""Resolve mounted free bases, initial servo targets and contact selectors once at load."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from fnmatch import fnmatchcase
import math

import mujoco
import numpy as np

from dimos.sim2.cbor import NamedCbor
from dimos.sim2.contacts import CONTACT_STATE, ContactForce, ContactSnapshot
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.mujoco.names import resolve, resolved, short_names
from dimos.sim2.physics.drives import UsdDrive, usd_drives
from dimos.sim2.projection import LAYOUT, property_row
from dimos.sim2.state import WORLD_PATH
from dimos.utils.usd_utils.pxr import frame_name

SCALAR_JOINTS = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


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
        self._contacts: dict[str, NamedCbor] = {}
        self._joint_owners: dict[str, str] = {}
        self.held: set[str] = set()
        layout: list[tuple[str, int, list[str], bool, str | None]] = []
        for name, body in self._roots.items():
            robot = self._robots.get(name)
            joints = [model.joint(index).name for index in self._joints_of(body)]
            layout.append(
                (name, body - 1, joints, robot is not None, robot.odom_frame if robot else None)
            )
        for joint in joint_ids:
            owners = [robot for robot in self._robots if joint.startswith(robot + "/")]
            if owners:
                self._joint_owners[joint] = max(owners, key=len)
        self._layout = layout
        self._layouts: dict[tuple[str, ...], NamedCbor] = {}
        self.initial: dict[str, UsdDrive] = {}
        for robot in simulated:
            for joint, drive in usd_drives(
                robot.model.usd, robot.model.asset_root, key=frame_name
            ).items():
                found = resolved(list(joint_ids), f"{robot.robot_id}/{joint}")
                if found is not None:
                    self.initial[found] = drive
        self._contact_rates = {
            r.robot_id: r.contact_rate_hz for r in simulated if r.contact_rate_hz > 0
        }
        # Selectors resolve once at load, so a typo or an overlap fails at startup.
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
        self._contact_next = dict.fromkeys(self._contact_rates, 0)
        self._contact_data = mujoco.MjData(self.model) if self._contact_next else None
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

        # Filter in bulk: a kitchen has hundreds of solver contacts nobody asked for.
        self._watched_geom = np.array(
            [bool(self._contact_owner.get(int(body))) for body in model.geom_bodyid],
            dtype=bool,
        )

        self.reset()

    def reset(self) -> None:
        self.held = {
            robot.robot_id for robot in self._robots.values() if robot.held_until_commanded
        }
        self._contact_next = dict.fromkeys(self._contact_rates, 0)
        self._contacts.clear()

    def commanded(self, names: list[str]) -> None:
        for name in names:
            if name in self._joint_owners:
                self.held.discard(self._joint_owners[name])

    def layout(self, joint_ids: tuple[str, ...]) -> NamedCbor:
        """The layout row, each entity's joints given by their index in the published ``joint_ids``."""
        if joint_ids not in self._layouts:
            index = {joint: position for position, joint in enumerate(joint_ids)}
            self._layouts[joint_ids] = property_row(
                WORLD_PATH,
                LAYOUT,
                [
                    [name, body, [index[joint] for joint in joints if joint in index], robot, odom]
                    for name, body, joints, robot, odom in self._layout
                ],
            )
        return self._layouts[joint_ids]

    def observations(
        self, data: mujoco.MjData, stamp_ns: int, joint_ids: tuple[str, ...]
    ) -> list[NamedCbor]:
        # Integer nanoseconds, so a deadline never misses its step to float rounding.
        now_ns = round(data.time * 1e9)
        due = {name for name, when in self._contact_next.items() if now_ns >= when}
        if due:
            # Refresh derived contacts on a scratch copy. Never disturb solver warm starts.
            assert self._contact_data is not None
            mujoco.mj_copyData(self._contact_data, self.model, data)
            mujoco.mj_forward(self.model, self._contact_data)
            self._publish_contacts(due, stamp_ns / 1e9, now_ns)
        return [self.layout(joint_ids), *self._contacts.values()]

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

    def _publish_contacts(self, due: set[str], stamp: float, now_ns: int) -> None:
        """Only requested entity contacts, over the existing typed world frame."""
        model, data = self.model, self._contact_data
        assert data is not None
        found: dict[str, list[ContactForce]] = {name: [] for name in due}
        force = np.zeros_like(data.cfrc_ext[0])
        contacts = data.contact
        valid = (contacts.efc_address >= 0) & (contacts.geom >= 0).all(axis=1)
        active = np.flatnonzero(valid)
        watched = self._watched_geom[contacts.geom[active]].any(axis=1)
        for index in active[watched].tolist():
            contact = contacts[index]
            body_a, body_b = (int(model.geom_bodyid[g]) for g in (contact.geom1, contact.geom2))
            owners = {
                owner
                for body in (body_a, body_b)
                for owner in self._contact_owner[body]
                if owner in due
            }
            if not owners:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            sample = ContactForce(
                body_a=self._body_id(body_a),
                body_b=self._body_id(body_b),
                point=tuple(contact.pos.tolist()),
                normal_on_b=tuple(contact.frame[:3].tolist()),
                normal_force_n=max(0.0, float(force[0])),
            )
            for owner in owners:
                found[owner].append(sample)
        for name in due:
            body = self._roots[name]
            twist = np.empty_like(data.cvel[0])
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, twist, 0)
            velocity = twist[[3, 4, 5, 0, 1, 2]]
            snapshot = ContactSnapshot(
                ts=stamp,
                entity=name,
                backend="mujoco",
                pose=(*data.xpos[body].tolist(), *data.xquat[body, [1, 2, 3, 0]].tolist()),
                velocity=tuple(velocity.tolist()),
                contacts=tuple(found[name]),
            )
            self._contacts[name] = property_row(
                self._body_ids[body - 1], CONTACT_STATE, snapshot.model_dump(mode="json")
            )
            # From the previous deadline, so a period that is not a whole number of steps does not drift.
            period_ns = round(1e9 / self._contact_rates[name])
            due_next = self._contact_next[name] + period_ns
            self._contact_next[name] = due_next if due_next > now_ns else now_ns + period_ns

    def _body_id(self, body: int) -> str:
        """The id a WorldState gives ``body``, or the world's own path for the world body."""
        return self._body_ids[body - 1] if body else WORLD_PATH

    def _joints_of(self, body: int) -> list[int]:
        """The single-dof joints in this body's subtree, not its kinematic tree, whose root is the scene frame the robot hangs off."""
        model = self.model
        return [
            j
            for j in range(model.njnt)
            if self._descends(int(model.jnt_bodyid[j]), body)
            and int(model.jnt_type[j]) in SCALAR_JOINTS
        ]

    def _descends(self, body: int, ancestor: int) -> bool:
        parents = self.model.body_parentid
        while body > 0:
            if body == ancestor:
                return True
            body = int(parents[body])
        return body == ancestor
